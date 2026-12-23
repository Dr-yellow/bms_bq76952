
#include "Com_debug.h"

int __io_putchar(int ch)
{
    uint8_t temp = (uint8_t)ch;

    HAL_UART_Transmit(&huart1, &temp, 1, 1000);

    return ch;
}
  

// void Debug_Printf(const char *format, ...)
// {
//     char buffer[256];

//     va_list args;
//     va_start(args, format);

//     int len = vsnprintf(buffer, sizeof(buffer), format, args);

//     va_end(args);

//     // 格式化失败，不发送
//     if (len < 0)
//     {
//         return;
//     }

//     // 防止缓冲区溢出
//     if (len >= sizeof(buffer))
//     {
//         len = sizeof(buffer) - 1;
//     }

//     // 发送串口数据
//     if (len > 0)
//     {
//         HAL_UART_Transmit(&huart2, (uint8_t *)buffer, (uint16_t)len, 1000);
//     }
// }
