# BQ76952 第 1 步：只读诊断

目标：STM32F103C8T6 裸机 HAL，使用 PB8/PB9 软件 I²C 和 USART1（115200、8N1），每秒读一次 BatteryStatus（0x12）。

- 只访问 0x12 的读事务：START → 0x10 → 0x12（读指针）→ 重复 START → 0x11 → 两字节 → STOP。默认 7 位地址 0x08，不带 CRC。
- 不发送 RESET，不写入保护或均衡配置，不发送 FET 命令。默认由板载 K2 唤醒；原先配置为输出的 PB0/PB1/PB3/PB5/PA8 不由诊断固件驱动，CubeMX 配置已同步。请确认板上这些信号有合适的默认电平。
- 如果 PB5 之前直连 TS2，先断电断开该线，再使用已确认接 TS2 的 K2/WAKE 按键。TS2 在 SHUTDOWN 时有约 5 V 弱上拉，PB5 不是 5 V 容忍引脚。不接充电器或负载进行首次测试；不发 FET 控制命令不等于芯片不会自主动作。
- PB8/PB9 需有 3.3 V 外部上拉，两板共地。按 K2 后，观察是否连续收到 `BatteryStatus=0x....`。不要求状态字固定。若读失败，串口将打印地址、寄存器指针或总线阶段。
- 在 Mac 工程根目录执行 `cmake --preset Debug` 和 `cmake --build --preset Debug`。现有 TIM2 配置未改动。

参考：[TI 数据手册](https://www.ti.com/lit/ds/symlink/bq76952.pdf#page=53) · [TI 技术参考手册](https://www.ti.com/lit/ug/sluuby2b/sluuby2b.pdf#page=74) · [ST 引脚表](https://www.st.com/resource/en/datasheet/stm32f103c8.pdf#page=32)
