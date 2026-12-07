"""底部「摩擦拟合」标签页：选 ARM_SPD_TEST 匀速记录的 CSV -> 选关节 / 是否配对 -> 拟合 Fc、Fv -> 导出 JSON。

算法在 model/friction_fit.py。CSV 由「记录 / 回放」页的「摩擦拟合」行记录，默认存到 Host/logs/friction/。
"""

from __future__ import annotations

import json
from pathlib import Path

from PySide6.QtCore import Qt
from PySide6.QtGui import QFont, QGuiApplication
from PySide6.QtWidgets import (QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QHBoxLayout, QLabel,
                               QLineEdit, QListWidget, QListWidgetItem, QPlainTextEdit, QPushButton,
                               QVBoxLayout, QWidget)

from ..model import friction_fit as ff

LOG_DIR = Path(__file__).resolve().parents[2] / "logs"
FRICTION_DIR = LOG_DIR / "friction"


class FrictionFitPanel(QWidget):
    def __init__(self, joint_count: int = 7, parent=None) -> None:
        super().__init__(parent)
        self.result: ff.FrictionResult | None = None

        # ---- 文件列表
        self.files = QListWidget()
        self.files.setToolTip("勾选的文件参与拟合。默认扫描 Host/logs/friction/")
        self.refresh_btn = QPushButton("扫描 logs/friction")
        self.refresh_btn.clicked.connect(self.scan)
        self.add_btn = QPushButton("添加…")
        self.add_btn.clicked.connect(self._add_files)
        self.clear_btn = QPushButton("清空")
        self.clear_btn.clicked.connect(self.files.clear)
        fb = QHBoxLayout()
        for b in (self.refresh_btn, self.add_btn, self.clear_btn):
            fb.addWidget(b)
        left = QVBoxLayout()
        left.addWidget(self.files, 1)
        left.addLayout(fb)

        # ---- 选项
        self.joint = QComboBox()
        self.set_joint_count(joint_count)
        self.torque = QComboBox()
        self.torque.addItem("实测力矩 torque_nm", "torque")
        self.torque.addItem("指令力矩 torque_cmd_nm", "cmd")
        self.paired = QCheckBox("配对消重力（正反转取其余关节角接近的一对）")
        self.paired.setChecked(True)
        self.paired.setToolTip("重力影响大的关节勾选；重力影响小、摩擦影响大的关节取消，直接回归（带常数项）")
        self.tol = QDoubleSpinBox()
        self.tol.setRange(0.1, 180.0)
        self.tol.setValue(5.0)
        self.tol.setSuffix(" °")
        self.tol.setToolTip("配对时，除被测关节外其余关节角的欧氏距离上限")
        self.min_speed = QDoubleSpinBox()
        self.min_speed.setRange(0.1, 1000.0)
        self.min_speed.setValue(2.0)
        self.min_speed.setSuffix(" dps")
        self.min_speed.setToolTip("被测关节 |速度| 低于它的行（起停、没转）丢弃")
        self.states = QLineEdit()
        self.states.setPlaceholderText("空=全部，如 9")
        self.states.setToolTip("只用这些 arm_state 的行")
        self.paired.toggled.connect(self.tol.setEnabled)

        def row(label: str, w: QWidget) -> QHBoxLayout:
            r = QHBoxLayout()
            r.addWidget(QLabel(label))
            r.addWidget(w, 1)
            return r
        mid = QVBoxLayout()
        mid.addLayout(row("被测关节", self.joint))
        mid.addLayout(row("拟合对象", self.torque))
        mid.addWidget(self.paired)
        mid.addLayout(row("配对容差", self.tol))
        mid.addLayout(row("最小速度", self.min_speed))
        mid.addLayout(row("模式", self.states))
        mid.addStretch(1)

        # ---- 动作 + 报告
        self.run_btn = QPushButton("拟合")
        self.run_btn.clicked.connect(self.run)
        self.save_btn = QPushButton("导出 JSON…")
        self.save_btn.setEnabled(False)
        self.save_btn.clicked.connect(self._save)
        self.copy_btn = QPushButton("复制报告")
        self.copy_btn.setEnabled(False)
        self.copy_btn.clicked.connect(lambda: QGuiApplication.clipboard().setText(self.report.toPlainText()))
        self.info = QLabel("")
        self.info.setObjectName("value")
        ab = QHBoxLayout()
        for b in (self.run_btn, self.save_btn, self.copy_btn):
            ab.addWidget(b)
        ab.addWidget(self.info, 1)
        self.report = QPlainTextEdit()
        self.report.setReadOnly(True)
        self.report.setLineWrapMode(QPlainTextEdit.NoWrap)
        f = QFont("Consolas")
        f.setStyleHint(QFont.Monospace)
        self.report.setFont(f)
        self.report.setPlaceholderText("勾选 CSV、选被测关节后点「拟合」。")
        right = QVBoxLayout()
        right.addLayout(ab)
        right.addWidget(self.report, 1)

        lay = QHBoxLayout(self)
        lay.addLayout(left, 2)
        lay.addLayout(mid, 2)
        lay.addLayout(right, 5)
        self.scan()

    def set_joint_count(self, n: int) -> None:
        cur = self.joint.currentData()
        self.joint.clear()
        for i in range(n):
            self.joint.addItem(f"J{i}", i)
        if cur is not None and cur < n:
            self.joint.setCurrentIndex(cur)

    # ------------------------------------------------------------ 文件
    def _paths(self, checked_only: bool = True) -> list[str]:
        out = []
        for i in range(self.files.count()):
            it = self.files.item(i)
            if not checked_only or it.checkState() == Qt.Checked:
                out.append(it.data(Qt.UserRole))
        return out

    def add_file(self, path: str | Path, checked: bool = True) -> bool:
        p = str(Path(path))
        if p in self._paths(False):
            return False
        it = QListWidgetItem(Path(p).name)
        it.setData(Qt.UserRole, p)
        it.setToolTip(p)
        it.setFlags(it.flags() | Qt.ItemIsUserCheckable)
        it.setCheckState(Qt.Checked if checked else Qt.Unchecked)
        self.files.addItem(it)
        return True

    def scan(self) -> int:
        n = 0
        if FRICTION_DIR.is_dir():
            for p in sorted(FRICTION_DIR.glob("*.csv")):
                n += self.add_file(p)
        return n

    def _add_files(self) -> None:
        ps, _ = QFileDialog.getOpenFileNames(self, "选择摩擦记录 CSV",
                                             str(FRICTION_DIR if FRICTION_DIR.is_dir() else LOG_DIR), "CSV (*.csv)")
        for p in ps:
            self.add_file(p)

    # ------------------------------------------------------------ 拟合
    def options(self) -> ff.FrictionOptions:
        txt = self.states.text().replace("，", ",").replace(" ", ",")
        states = [int(x) for x in txt.split(",") if x.strip()] or None
        return ff.FrictionOptions(joint=int(self.joint.currentData()), torque_col=self.torque.currentData(),
                                  paired=self.paired.isChecked(), min_speed_dps=self.min_speed.value(),
                                  pair_tol_deg=self.tol.value(), arm_states=states)

    def run(self) -> ff.FrictionResult | None:
        self.result = None
        self.save_btn.setEnabled(False)
        self.copy_btn.setEnabled(False)
        try:
            paths = self._paths()
            if not paths:
                raise ValueError("没有勾选任何 CSV")
            self.result = ff.fit(paths, self.options())
        except (OSError, ValueError, KeyError) as e:
            self.report.setPlainText(f"错误: {e}")
            self.info.setText("拟合失败")
            return None
        r = self.result
        self.report.setPlainText(ff.format_report(r))
        self.save_btn.setEnabled(True)
        self.copy_btn.setEnabled(True)
        self.info.setText(f"J{r.joint}  Fc {r.fc:.4f} N·m  Fv {r.fv:.2e}  RMSE {r.rmse:.4f}")
        return r

    def _save(self) -> None:
        if self.result is None:
            return
        FRICTION_DIR.mkdir(parents=True, exist_ok=True)
        p, _ = QFileDialog.getSaveFileName(self, "导出拟合结果",
                                           str(FRICTION_DIR / f"friction_J{self.result.joint}.json"), "JSON (*.json)")
        if p:
            Path(p).write_text(json.dumps(self.result.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8")
            self.info.setText(f"已导出 {Path(p).name}")
