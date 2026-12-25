# 大疆遥控器模块使用说明

## 1. 示例代码

```C
{
    if (DBus_Init() == 0U)
    {
        Error_Handler();
    }

    // 开始无限循环，持续刷新遥控器数据
    while (1)
    {
        DBus_Refresh();
    }
}

```

## 2.调用

```C
##include "Dbus.h"

    remoter.ch1;
    remoter.mouse.x;
    remoter.kb.bit.w;

```
