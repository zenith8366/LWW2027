#!/usr/bin/env bash
# 在 PC 上验证 motor.c 的倒推保护（不需要 STM32 工具链）
set -e
cd "$(dirname "$0")/../.."          # 回到仓库根
gcc -std=c11 -Wall -Wextra \
    -Ifirmware/test/host -Ifirmware/Core/Inc \
    firmware/test/host/test_motor.c firmware/Core/Src/motor.c \
    -o firmware/test/host/t_motor
./firmware/test/host/t_motor
