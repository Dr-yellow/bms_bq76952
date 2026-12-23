
#ifndef __COM_DEBUG_H__
#define __COM_DEBUG_H__

#include "usart.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// 日志输出开关
#define DEBUG_LOG_ENABLE 1

int __io_putchar(int ch);

#if DEBUG_LOG_ENABLE

// 提取文件名，兼容 Windows 和 Mac/Linux 路径分隔符
#define DEBUG_FILE_NAME \
    (strrchr(__FILE__, '/') ? strrchr(__FILE__, '/') + 1 : \
    (strrchr(__FILE__, '\\') ? strrchr(__FILE__, '\\') + 1 : __FILE__))

// 日志打印：文件名 + 行号 + 用户信息
#define debug_printf(format, ...) \
    printf("[%s:%d] " format, DEBUG_FILE_NAME, __LINE__, ##__VA_ARGS__)

#else

#define debug_printf(format, ...) ((void)0)

#endif // DEBUG_LOG_ENABLE

#endif // __COM_DEBUG_H__
