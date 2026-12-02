import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

from test_c_gravity import _find_vcvars  # noqa: E402

FW = ROOT.parent / "Real" / "DIYcontroller" / "LibSE"
STUB = ROOT / "tests" / "c_stub"
DRIVER = ROOT / "tests" / "c_rsmotor_driver.c"
SRC = [FW / "Drivers" / "Motor" / "RSMotor" / "RSMotor.c", DRIVER]
INC = [
    STUB,
    FW / "Drivers" / "Motor",
    FW / "Drivers" / "Motor" / "RSMotor",
]

RS03 = 0
RS04 = 1
MODE_MIT = 4
MODE_TORQUE = 2
MODE_CURRENT = 3
MODE_POSITION = 0


def build(out: Path) -> bool:
    for cc in ("gcc", "clang"):
        exe = shutil.which(cc)
        if exe:
            cmd = [
                exe,
                "-std=gnu99",
                "-O1",
                *[f"-I{i}" for i in INC],
                *map(str, SRC),
                "-lm",
                "-o",
                str(out),
            ]
            return subprocess.run(cmd, capture_output=True).returncode == 0

    vc = _find_vcvars()
    if vc is None:
        return False
    flags = " ".join(f'/I"{i}"' for i in INC)
    files = " ".join(f'"{s}"' for s in SRC)
    bat = (
        f'call "{vc}" >nul && cl /nologo /O1 /W3 /std:c11 '
        f'/D_CRT_SECURE_NO_WARNINGS {flags} {files} '
        f'/Fe:"{out}" /Fo:"{out.parent}/"'
    )
    result = subprocess.run(
        bat,
        shell=True,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        cwd=out.parent,
    )
    if result.returncode != 0:
        print(result.stdout[-3000:], result.stderr[-1000:])
    return result.returncode == 0


class TestRSMotor(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.exe = Path(cls.tmp.name) / "rsmotor.exe"
        if not build(cls.exe):
            raise unittest.SkipTest("no host C compiler")

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_commands(self, *commands):
        result = subprocess.run(
            [str(self.exe)],
            input="\n".join(commands) + "\n",
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=30,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        return result.stdout.strip().splitlines()

    @staticmethod
    def init_line(model=RS03, motor_id=1, master_id=0, mode=MODE_MIT):
        return f"init {model} {motor_id} {master_id} 32768 0 {mode}"

    def test_enable_uses_extended_private_protocol(self):
        out = self.run_commands(self.init_line(), "enable", "frames")
        frames = out[: out.index("END")]
        self.assertEqual(frames[0], "04000001 00 00 00 00 00 00 00 00")
        self.assertEqual(frames[1], "12000001 05 70 00 00 00 00 00 00")
        self.assertEqual(frames[2], "03000001 00 00 00 00 00 00 00 00")

    def test_command_id_contains_configured_master_id(self):
        out = self.run_commands(
            self.init_line(motor_id=4, master_id=3),
            "enable",
            "frames",
        )
        frames = out[: out.index("END")]
        self.assertEqual(frames[0], "04000304 00 00 00 00 00 00 00 00")
        self.assertEqual(frames[1], "12000304 05 70 00 00 00 00 00 00")
        self.assertEqual(frames[2], "03000304 00 00 00 00 00 00 00 00")

    def test_torque_only_motion_frame_uses_big_endian_payload(self):
        out = self.run_commands(
            self.init_line(),
            "enable",
            "clearframes",
            "torque 6",
            "torque 6",
            "frames",
        )
        frames = out[: out.index("END")]
        torque_raw = round((6 - (-60)) * 65535 / 120)
        expected_id = (1 << 24) | (torque_raw << 8) | 1
        self.assertEqual(
            frames[2],
            f"{expected_id:08X} 80 00 80 00 00 00 00 00",
        )

    def test_rs04_feedback_decodes_velocity_torque_and_temperature(self):
        out = self.run_commands(
            self.init_line(RS04),
            "feedback 1 0 32768 49152 49152 250",
            "dump",
        )
        values = [float(v) for v in out[-1].split()]
        self.assertAlmostEqual(values[2], 7.5, places=2)
        self.assertAlmostEqual(values[3], 60.0, places=1)
        self.assertEqual(values[4], 25)

    def test_mech_position_read_updates_multi_turn_feedback(self):
        out = self.run_commands(
            self.init_line(),
            "mechpos 1.25",
            "dump",
        )
        values = [float(v) for v in out[-1].split()]
        self.assertAlmostEqual(values[0], 1.25, places=3)
        self.assertAlmostEqual(values[1], 1.25, places=3)

    def test_position_mode_writes_csp_mode_then_loc_ref(self):
        out = self.run_commands(
            self.init_line(mode=MODE_POSITION),
            "enable",
            "clearframes",
            "mode 0",
            "value 1.5",
            "value 1.5",
            "frames",
        )
        frames = out[: out.index("END")]
        self.assertEqual(len(frames), 2)
        self.assertTrue(frames[0].startswith("12000001 16 70 00 00"))
        self.assertTrue(frames[1].startswith("12000001 16 70 00 00"))

    def test_current_mode_clamps_to_model_limit(self):
        out = self.run_commands(
            self.init_line(model=RS03, mode=MODE_CURRENT),
            "enable",
            "clearframes",
            "value 100",
            "frames",
        )
        frame = out[0].split()
        self.assertEqual(frame[:4], ["12000001", "06", "70", "00"])
        value_bytes = bytes(int(v, 16) for v in frame[5:9])
        self.assertAlmostEqual(struct.unpack("<f", value_bytes)[0], 43.0)

    def test_feedback_binding_uses_motor_id_mask(self):
        out = self.run_commands(
            self.init_line(motor_id=7, master_id=3),
            "mechpos 0.5",
            "dump",
        )
        self.assertAlmostEqual(float(out[-1].split()[0]), 0.5, places=3)


if __name__ == "__main__":
    unittest.main()
