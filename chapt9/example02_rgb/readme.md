# ESP32-S3 WS2812B 彩虹闪烁

板载 WS2812B 数据引脚为 GPIO48，使用 Arduino 框架内置的 `neopixelWrite()`，无需额外库。
红、橙、黄、绿、青、蓝、紫依次循环，每种颜色亮 1 秒、灭 1 秒，颜色强度为 30（范围 0～255）。

## 编译与上传

在本示例目录中执行（先按实际端口调整 `platformio.ini`）：

```bash
~/.platformio/penv/bin/pio run -e fishbot
~/.platformio/penv/bin/pio run -e fishbot -t upload
~/.platformio/penv/bin/pio device monitor -e fishbot
```

上传前关闭串口监视器。WSL USB 共享与权限设置见
[Hello World 项目说明](../example_project/readme.md)。
