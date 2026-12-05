# HubFoc

## 电机参数

本分支用于 2804 轮毂电机，以下电机参数参考商家 `2804电机工程图.png`。

| 参数 | 数值 |
| --- | --- |
| 额定电压 | 12 V（工程图推荐供电 7.4～16 V） |
| 额定电流 | 0.5 A |
| 相电阻 / 相电感 | 2.55 Ω / 0.86 mH，作为 PI 初始参数，需实测确认 |
| 转速常数 Kv | 220 rpm/V |
| 极对数 | 7（14 极） |
| 编码器 | AS5600 |
| 实际母线电压 | 24 V，软件按真实母线计算 PWM |
| 目标 iq 限幅 | ±0.5 A；更大的 CAN 电流指令会被限幅 |
| 对齐电压 / 电流环电压矢量上限 | 2 V / 6 V |
| 电流环频率 / 带宽参数 | 约 10 kHz / 200 Hz |

24 V 母线超出工程图推荐供电范围，软件限幅不改变 PWM 脉冲电压。
首次运行会因极对数不匹配而重新校准原 14 极对电机的 Flash 参数；若 Flash 已有其他 7 极对电机参数，也必须重新校准。

## CAN 数据格式

经典 CAN，1 Mbps，11 位标准数据帧，DLC = 8。仅支持两个轮毂 ID：1（左轮）、2（右轮）。
多字节字段统一采用**大端（高字节在前）、有符号二进制补码**。

## 下发：目标电流

主控 → 全部轮毂板，CAN ID：`0x090`。编号 1 为左轮，2 为右轮。
仅接受 0x090 电流指令，500 ms 无有效指令则失能。

| 字节 | 字段 | 类型 | 单位 |
| --- | --- | --- | --- |
| DATA[0..1] | Hub 1（左轮）目标 iq | int16 | 0.001 A/LSB |
| DATA[2..3] | Hub 2（右轮）目标 iq | int16 | 0.001 A/LSB |
| DATA[4..7] | 保留，填 0 | — | — |


编码值 = `round(iq[A] × 1000)`；每块板仅使用自身 ID 对应字段，未使用槽位填 0。

示例：左轮 +0.060 A、右轮 −0.060 A：

```text
ID: 0x090    DATA: 00 3C FF C4 00 00 00 00
```

## 上报：角度与速度

轮毂板 → 主控，CAN ID：`0x110 + 电机ID`，即 1、2 号对应 `0x111`、`0x112`。
两块轮毂板的编号不能重复。

| 字节 | 字段 | 类型 | 单位 |
| --- | --- | --- | --- |
| DATA[0..3] | 连续机械角度（跨圈展开、卡尔曼滤波） | int32 | 0.001 rad/LSB |
| DATA[4..5] | 机械角速度 | int16 | 0.01 rad/s/LSB |
| DATA[6..7] | 保留 | — | 固定 00 00 |

解码：`角度[rad] = int32值 × 0.001`；`速度[rad/s] = int16值 × 0.01`。

示例：1 号电机角度 −1.250 rad，速度 +3.45 rad/s：

```text
ID: 0x111    DATA: FF FF FB 1E 01 59 00 00
```

## 上报周期与滤波参数

| 项目 | 当前设置 |
| --- | --- |
| CAN 上报周期 | 1 ms（1 kHz），CAN 初始化成功后由 SysTick 提交发送；邮箱忙则跳过本次 |
| 角度卡尔曼模型 | 一维，A = H = 1；仅处理上报角度，不参与 FOC 换相 |
| 过程噪声 Q | `0.0005`，每次有效滤波更新加入一次 |
| 测量噪声 R | `0.1` |
| 初始状态 | 首次有效角度作为估计值，初始协方差 P = 0 |
| 角度滤波更新间隔 | 至少 1 ms，在主循环读取成功后更新；读取失败保持原值 |
| 速度估计 | α-β 观测器，α = 0.12、β = 0.002；使用原始连续角度，约 1 ms 更新，按实际 dt 预测与修正 |
| 速度初值与异常处理 | 首次有效角度初始化、初始速度为 0；读取失败保持估计，恢复后使用距上次有效更新的 dt |

角度参数位于 `Components/FOC/MagneticSensor.c` 的 `REPORT_ANGLE_KALMAN_Q/R` 和 `REPORT_ANGLE_PERIOD_MS`。
增大 R 或减小 Q 会更平滑，但滞后更大。上报使用最新缓存，1 kHz 上报不保证每帧都有新的编码器测量值。
速度参数为同文件的 `VELOCITY_OBSERVER_ALPHA/BETA`，增益按约 1 ms 更新选取；增大 β 会加快速度响应，也会增加抖动。观测器只用于上报速度，不改变 FOC 换相角度。

## 固件与 ID 设置

| 文件 | 用途 |
| --- | --- |
| `build/firmware/Hub-ID1.hex` | 左轮，默认 ID 1 |
| `build/firmware/Hub-ID2.hex` | 右轮，默认 ID 2 |
| `build/Debug/Hub.elf` | Ozone 调试，Debug 预设默认 ID 2 |

打开 `HubFoc.code-workspace`。普通调试构建：

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

指定 ID 构建 Release（将 1 改为 2 可构建右轮）：

```powershell
cmake --preset Release -B build/Release-ID1 -DMOTOR_APP_DEFAULT_ID=1
cmake --build build/Release-ID1
arm-none-eabi-objcopy -O ihex build/Release-ID1/Hub.elf build/firmware/Hub-ID1.hex
```

仅允许 ID 1、2。启动时优先使用 Flash 中有效的 ID，否则使用固件默认 ID；尚未提供 CAN 或串口修改 ID 的命令。
