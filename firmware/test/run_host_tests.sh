#!/usr/bin/env bash
# 在 PC 上验证电机、速度帧和停止输出，不需要 STM32 工具链。
set -e
cd "$(dirname "$0")/../.."          # 回到仓库根
gcc -std=c11 -Wall -Wextra \
    -Ifirmware/test/host -Ifirmware/Core/Inc \
    firmware/test/host/test_motor.c firmware/Core/Src/motor.c \
    -o firmware/test/host/t_motor
./firmware/test/host/t_motor
gcc -std=c11 -Wall -Wextra -Ifirmware/test/host -Ifirmware/Core/Inc \
    -Dmain=firmware_entry -c firmware/Core/Src/main.c \
    -o firmware/test/host/firmware_entry.o
gcc -std=c11 -Wall -Wextra -Ifirmware/test/host -Ifirmware/Core/Inc \
    firmware/test/host/test_control.c firmware/Core/Src/motor.c \
    firmware/Core/Src/drive.c firmware/Core/Src/proto.c \
    firmware/test/host/firmware_entry.o -o firmware/test/host/t_control
./firmware/test/host/t_control
