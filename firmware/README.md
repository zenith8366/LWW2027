# firmware/ — STM32F405RGT6 固件骨架

对应文档：
- 引脚与时序：《小车搭建》第三/四/五节
- 帧协议、指令语义、状态上报：《树莓派 5 ↔ STM32 通信接口规范》第三/四/五章

## 分层

```
Core/Inc/proto.h   Core/Src/proto.c    帧解析、CRC16、ACK、STATUS 组包
Core/Inc/motor.h   Core/Src/motor.c    DRV8871 驱动、斜坡和反转保护
Core/Inc/drive.h   Core/Src/drive.c    车体速度到四轮目标的开环换算
Core/Src/main.c                        初始化 + 1 kHz 控制环 + 20 Hz 标 STATUS + 看门狗
```

## 三条硬约束

1. **通信或速度指令超时 200 ms 后停止驱动**。`0x14` 使用制动。
2. **`0x15 EMERGENCY_STOP` 停止驱动并置 FAULT**。清故障通过 `0x19`，新的运动需要重新发送速度。
3. **看门狗 500 ms**：主循环喂狗，串口解析线程不许直接操作电机。

## 接线与供电

完整线束与检查表见[小车搭建](../docs/02-硬件电控/小车搭建.md)。接线与 CubeMX 按下表规划。初始化进度见本文末尾。

| 功能 | STM32 引脚 | 连接 |
|---|---|---|
| 左前驱动 | PA8 / PC8 | DRV8871 IN1 / IN2，TIM1_CH1 / GPIO |
| 右前驱动 | PA9 / PC9 | DRV8871 IN1 / IN2，TIM1_CH2 / GPIO |
| 左后驱动 | PA10 / PC10 | DRV8871 IN1 / IN2，TIM1_CH3 / GPIO |
| 右后驱动 | PA11 / PC11 | DRV8871 IN1 / IN2，TIM1_CH4 / GPIO |
| 左前编码器 A/B | PA0 / PA1 | TIM2 |
| 右前编码器 A/B | PB4 / PB5 | TIM3，调试模式设为 Serial Wire |
| 左后编码器 A/B | PB6 / PB7 | TIM4 |
| 右后编码器 A/B | PC6 / PC7 | TIM8 |
| UART TX/RX | PA2 / PA3 | Pi 物理针脚 10 / 8，另接公共 GND |
| I²C SCL/SDA | PB10 / PB11 | TCA9548A 上游，3.3 V |
| SPI SCK/MISO/MOSI | PA5 / PA6 / PA7 | ICM-20602 |
| IMU CS/INT | PB12 / PB13 | ICM-20602 片选与中断 |

3S 电池经 F_MAIN、SW1 接 PDB。PDB 经 F_COMPUTE、SW2 接 P23C。P23C 的 PD USB-C 口给 Pi 供电，另一路 5 V USB-C 给核心板供电。PDB 经 SW3 分出 F_MOTOR 和 F_SENS 两路。F_MOTOR 后的电池电压接四块 DRV8871 的 VM，F_SENS 后接 DCP3512。DCP3512 固定 5 V 给四个 ToF 供电。编码器、IMU 和 TCA9548A 使用核心板 3.3 V。

接线前核对 PA11 的 USB FS 走线、核心板 3.3 V 余量和 TCA9548A 模块的上拉电压。当前未接电池采样，固件上报的 `battery_mv=0` 表示未知。PB0 和 PB1 未分配外部信号。软件故障通过明确的清除指令 `0x19` 清除。

## 驱动差异（详见《小车搭建》§三）

| 驱动 | 引脚 | 正转 | 反转（倒推） |
|---|---|---|---|
| DRV8871（当前四轮） | IN1=PWM, IN2=DIR | IN2=0, IN1=d | IN2=1, IN1=1−d |

反向时 IN2=1，IN1 的高电平占空比按 1−d 换算。正向直接使用 d。实际速度需按电压和负载标定。

`motor_apply()` 里按 `MOTOR_TYPE_*` 分支，**不要**把 1−d 的逻辑散到别处。

## 倒推保护（已写死在 motor.c）

| 常量 | 值 | 作用 |
|---|---|---|
| `REV_DUTY_MIN` | 50‰ | 慢于这个值的倒推实际是刹车为主，`motor_set()` 直接抬到 50‰ |
| `REV_MAX_MS` | 3000 ms | 连续倒推超时：目标强制归零、滑行、锁定倒推 |
| `REV_GAP_MS` | 200 ms | 任一轮超时后四轮一起停止，冷却 200 ms 后接受新目标 |

`motor_set()` 接收带符号的驱动比例（-950…950‰）。负数对应反转。`motor_update()` 负责斜坡和计时。
`motor_reverse_locked(w)` 可查询四轮是否处于冷却锁定态。

## 编译

```bash
make            # 需要 arm-none-eabi-gcc + STM32CubeF4 HAL
make flash      # 依赖 st-flash 或 openocd
```

`motor.c` 的倒推保护可以在 PC 上直接验证，不需要硬件：

```bash
bash firmware/test/run_host_tests.sh    # 电机、速度帧、方向电平、停止与超时测试
```

## 尚未实现（骨架明确留白）

- 编码器 TIM2/3/4/8 的 CubeMX 初始化（PB4 必须把 Debug 设成 Serial Wire）
- ICM-20602 SPI 读取与姿态解算
- 通过 I²C2 控制 TCA9548A，并由 STM32 分时读取四路 ToF
- 0x11 定距、0x12 旋转、0x13 推棋和 0x16 作业端切换。当前返回 REJECTED

## 速度控制与停止

`MSG_SPEED` 使用 vx、vy、w 三个 int16 小端字段。vy 只接受 0。正角速度对应左轮减速、右轮加速。`drive.c` 按轮距和标称轮速计算四轮目标，超限时同比缩放。初始参数在 `drive_config.h` 中。实测轮径、轮距后与 `pi/config/board.yaml` 同步。

当前采用开环前馈。编码器读取与闭环调速仍待实现。速度帧超过 200 ms 未刷新时停止驱动。心跳不能延长速度指令有效期。软件停止等故障锁定期间拒绝非零速度。有效速度命令可清除超时位。清故障后需要新的指令。

DRV8871 制动时保持 IN1=1、IN2=1。滑行时保持 IN1=0、IN2=0。TIM1 应配置为 PWM1、有效高电平，ARR 应小于 65535。停止时生成更新事件以加载比较值，随后设置方向 GPIO。实车须测量两个输入的电平和切换波形。

STATUS 的 vx 和角速度为指令值。角速度以 int16 毫度每秒上报，超出范围时限幅。每轮 duty 使用 0 至 65535 表示驱动比例，制动时为 0。
