![alt text](image.png)

* 关节冗余自由度辨识
```
输入：6×7 的 J（7 个关节，6 维任务）
for 每个关节 i：
    M ← 删掉第 i 列后的 6×6 矩阵
    if det(M) ≡ 0：        // 对任意位形都为零
        关节 i 是非冗余关节
    else：
        关节 i 是候选冗余关节

```
![alt text](image-1.png)

## 工程臂（engineer26orangemaster）DH 表

来源：`BSP/Inc/robotic.h`、`BSP/Src/robotic.c` 的 `Forward_Kinematics`。改进 DH（Craig），长度单位 mm，PUMA 型 6 轴。

| i | α(i-1) | a(i-1) | d(i) | θ(i) | 固件宏 |
|---|--------|--------|------|------|--------|
| 1 | 0 | 0 | 0 | q1 | JointAlpha0, JointA1 |
| 2 | -90° | 0 | 0 | q2 | JointAlpha1 |
| 3 | 0 | 360 | 0 | q3 | JointAlpha2, JointA2, JointD3 |
| 4 | -90° | 20 | 366.95 | q4 | JointAlpha3, JointA3, JointD4 |
| 5 | 90° | 0 | 0 | q5 | JointAlpha4 |
| 6 | -90° | 0 | 0 | q6 | JointAlpha5 |

* 关节角 `Real_Joint[i]` 是 θ 的输入。J0 取反，且没有 `Init_Joint` 偏置，零点就是 Reset 标定位置（`InitAngle`）。
* `robotic.h` 里还有 `error1..6 = 0, 162, -90, 0, 0, 0`，看起来是 θ 偏置，但在 .c 文件里没有搜到引用，未确认，表中没有计入。
* 逆解（`Inverse_Kinematics`）用同一组 a2、a3、d3、d4。