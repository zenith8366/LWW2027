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

## 驱动差异（详见《小车搭建》§三）

| 驱动 | 引脚 | 正转 | 反转（倒推） |
|---|---|---|---|
| DRV8871（当前四轮） | IN1=PWM, IN2=DIR | IN2=0, IN1=d | IN2=1, IN1=1−d |

倒推要慢就得让 IN1 占空比高（40 mm/s → 约 0.75），但**永远留 5% 余量**（`PWM_MAX_PERMILLE = 950`），否则 IN1=1 进刹车态。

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
- TOF 四路分时（若把测距也搬上 MCU）
