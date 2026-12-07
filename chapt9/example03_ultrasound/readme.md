# ESP32-S3 HC-SR04 超声波测距

当前保留原测距代码，串口波特率 115200，预期输出 `Distance: xx.xx cm`。
每次测量后延时 500 ms，等待回波还会增加耗时；当前未单独处理 `pulseIn()` 超时返回 0，不能将其视为有效距离。

## HC-SR04 硬件接入（待验证）

**当前状态：缺少 Echo 分压所需电阻，暂不接入传感器，代码尚未经过实物测试。**
接线前断开 USB 和其他电源，完成分压及引脚调整后再上电验证。

| HC-SR04 引脚 | 接线计划及当前代码对应关系 |
| --- | --- |
| VCC | 接开发板可用的 5V 电源引脚，按实际板卡引脚标识确认 |
| GND | 接 ESP32-S3 GND，传感器与开发板必须共地 |
| Trig | 接 GPIO21，对应当前代码的 `TRIG = 21` |
| Echo | 经分压后接可用输入 GPIO；当前代码为 `ECHO = 20`，存在下述 USB 冲突，接入前必须调整 |

### Echo 电平转换

HC-SR04 使用 5V 供电，Echo 为约 5V 电平，**不能直接接 ESP32-S3 GPIO**。
可准备 1kΩ 和 2kΩ 电阻，按下面的方向分压：

```text
HC-SR04 Echo ── 1kΩ ──┬── ESP32-S3 Echo 输入 GPIO（需另选）
                      │
                     2kΩ
                      │
                     GND
```

输入节点电压约为 `5 × 2 / (1 + 2) = 3.33V`。
缺少分压电阻时，不要将 Echo 直接接到开发板。

### 当前 GPIO20 与原生 USB 冲突

当前 `src/main.cpp` 使用 `#define ECHO 20`，但 ESP32-S3 的 GPIO20 是原生 USB D+，
GPIO19 是 USB D−。本项目通过原生 USB 上传和监视串口，不能同时将 GPIO20 用作 Echo。
这类引脚冲突可能影响 USB 连接，不能仅将 USB 消失归因于供电不足。

后续需依据实际开发板确认一个空闲、已引出的 GPIO，修改 `ECHO` 定义，
并将分压节点接到相同引脚。此处仅记录当前代码和待处理项，尚未修改测距代码。
引脚依据见 [Espressif：ESP32-S3 串口连接说明](https://docs.espressif.com/projects/esp-idf/en/v5.4.2/esp32s3/get-started/establish-serial-connection.html)。


## 编译与上传

在本示例目录中执行（先按实际端口调整 `platformio.ini`）：

```bash
~/.platformio/penv/bin/pio run -e fishbot
~/.platformio/penv/bin/pio run -e fishbot -t upload
~/.platformio/penv/bin/pio device monitor -e fishbot
```

上传前关闭串口监视器。WSL USB 共享与权限设置见
[Hello World 项目说明](../example_project/readme.md)。
