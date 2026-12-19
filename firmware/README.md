# firmware/ — STM32F405RGT6 固件骨架

对应文档：
- 引脚与时序：《小车搭建》第三/四/五节
- 帧协议、指令语义、状态上报：《树莓派 5 ↔ STM32 通信接口规范》第三/四/五章

## 分层

```
Core/Inc/proto.h   Core/Src/proto.c    帧解析、CRC16、ACK、STATUS 组包
Core/Inc/motor.h   Core/Src/motor.c    DRV8871(IN/IN) 驱动抽象 + 斜坡 + 倒推保护
Core/Src/main.c                        初始化 + 1 kHz 控制环 + 20 Hz 标 STATUS + 看门狗
```

## 三条硬约束

1. **上位机命令超时 200 ms 未续 → 速度归零**（不是停车，是归零；停车是 `0x14`）。
2. **`0x15 EMERGENCY_STOP` 必须立即断 PWM 并置 FAULT，任何状态下都受理**，清故障只能 `0x19`。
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

反向时 IN2=1，IN1 的高电平占空比按 1−d 换算。现有固件将最小反向目标限制为 50‰。实际速度需按电压和负载标定。

`motor_apply()` 里按 `MOTOR_TYPE_*` 分支，**不要**把 1−d 的逻辑散到别处。

## 倒推保护（已写死在 motor.c）

| 常量 | 值 | 作用 |
|---|---|---|
| `REV_DUTY_MIN` | 50‰ | 慢于这个值的倒推实际是刹车为主，`motor_set()` 直接抬到 50‰ |
| `REV_MAX_MS` | 3000 ms | 连续倒推超时：目标强制归零、滑行、锁定倒推 |
| `REV_GAP_MS` | 200 ms | 锁定后滑行满 200 ms 才解锁，避免紧接着再推 |

`motor_set()` 只接带符号速度（-950…950），负数即倒推；`motor_update()` 里计时。
`motor_reverse_locked(w)` 可查询某个轮是否处于锁定态。

## 编译

```bash
make            # 需要 arm-none-eabi-gcc + STM32CubeF4 HAL
make flash      # 依赖 st-flash 或 openocd
```

`motor.c` 的倒推保护可以在 PC 上直接验证，不需要硬件：

```bash
bash firmware/test/run_host_tests.sh    # 13 项检查：映射、下限、3 s 超时、锁定/解锁
```

## 尚未实现（骨架明确留白）

- 编码器 TIM2/3/4/8 的 CubeMX 初始化（PB4 必须把 Debug 设成 Serial Wire）
- ICM-20602 SPI 读取与姿态解算
- 通过 I²C2 控制 TCA9548A，并由 STM32 分时读取四路 ToF

当前 `MSG_SPEED` 分支只记录速度，尚未调用 `motor_set()` 更新四轮目标。`motor_stop_all()` 的 IN1/IN2 停止输出也需按驱动真值表核对。联调前先处理这两处。
