# ESP32-S3 在 WSL2 下使用 PlatformIO

本项目使用 Arduino 框架，每秒通过 `Serial` 输出一次 `Hello, Arduino!`。

其他独立示例：

- [WS2812B 彩虹闪烁](../example02_rgb/readme.md)
- [HC-SR04 超声波测距（未经实物测试）](../example03_ultrasound/readme.md)

当前通过 ESP32-S3 原生 USB Serial/JTAG 接口连接电脑，Windows 中设备为
`303a:1001 USB JTAG/serial debug unit`，转接到 WSL 后为 `/dev/ttyACM0`。
BUSID 和串口名称可能随插口或设备状态变化，以下值仅为当前示例。

## 1. 首次安装和共享 USB

保持 WSL 终端打开。在 Windows **管理员 PowerShell** 中安装：

```powershell
winget install --interactive --exact dorssel.usbipd-win
```

重新打开管理员 PowerShell，插入开发板并查看设备：

```powershell
usbipd list
```

找到开发板的 BUSID。本次为 `5-3`，按实际列表替换：

```powershell
usbipd bind --busid 5-3
usbipd attach --wsl --busid 5-3
```

`bind` 允许设备共享，通常只需一次，需管理员权限。
`attach` 将设备交给 WSL，无需管理员权限；连接期间 Windows 程序不能同时使用该设备。

## 2. 首次设置串口权限

在 WSL 中检查设备和当前用户组：

```bash
ls -l /dev/ttyACM*
id -nG
```

设备通常显示为 `root dialout`、权限 `crw-rw----`，只有所有者和组成员可读写。
如果用户不属于 `dialout`，上传会报 `Permission denied`。执行：

```bash
sudo usermod -aG dialout "$USER"
newgrp dialout
```

`usermod` 永久增加用户组，`-aG` 表示追加组而保留已有组。
`newgrp` 打开一个立即使用该组的新 shell；在这个终端中上传即可。
`id -nG` 应包含 `dialout`。

要让已有 VS Code 窗口也获得权限，保存文件并关闭 WSL 中的程序，
在 Windows PowerShell 执行 `wsl --shutdown`，然后重新打开 WSL、执行 USB attach，
再从 WSL 中打开项目。此操作会停止所有 WSL 发行版。
以后重新登录会自动获得组权限，不需要再次执行 `usermod` 或 `newgrp`。

## 3. 编译、上传和查看输出

在项目目录的 WSL 终端执行：

```bash
~/.platformio/penv/bin/pio run -e fishbot -t upload
~/.platformio/penv/bin/pio device monitor -e fishbot
```

也可以在 WSL 的 VS Code 中使用 PlatformIO 的 Upload 和 Monitor 按钮。
上传前关闭串口监视器；命令行监视器可用 `Ctrl+C` 退出。
上传以 `SUCCESS` 为成功标志，监视器应每秒显示 `Hello, Arduino!`。

## 4. platformio.ini 配置说明

当前使用的配置：

```ini
[env:fishbot]
platform = espressif32
board = esp32-s3-devkitc-1
framework = arduino

upload_port = /dev/ttyACM0
monitor_port = /dev/ttyACM0
upload_speed = 115200
monitor_speed = 115200

build_flags =
    -D ARDUINO_USB_CDC_ON_BOOT=1
```

`fishbot` 是自定义环境名称。此板型默认对应 8 MB Flash、无 PSRAM，
模块完整型号尚未确认；后续使用其他容量或 PSRAM 时需核对配置。

| 配置 | 作用 | 是否必须显式设置 |
| --- | --- | --- |
| `upload_port` | 上传使用的串口 | 否，省略后尝试自动检测；多设备时建议指定 |
| `monitor_port` | 串口监视器使用的端口 | 否，可自动检测或交互选择；指定可减少选错设备 |
| `upload_speed` | 上传器使用的波特率 | 否，省略使用板型默认值；115200 是保守设置，原生 USB 的实际吞吐量并非由此值直接决定 |
| `monitor_speed` | 串口监视器波特率 | 建议保留 115200，与代码 `Serial.begin(115200)` 一致；默认是 9600。原生 USB CDC 不像物理 UART 那样按此速率传输 |
| `ARDUINO_USB_CDC_ON_BOOT=1` | 启用启动时 USB CDC，让本项目的 `Serial` 经原生 USB 输出 | 当前原生 USB 串口示例建议保留；它不是解决串口权限或进入 ROM 下载模式的条件 |

上传速度和监视速度互相独立，无需相等。
如果改为外部 USB 转 UART 接口并使用 UART0 输出，不应直接照搬原生 USB 的 CDC 配置。
当前板型已提供 USB 模式配置，无需为本例额外添加 `ARDUINO_USB_MODE`。

## 5. 重启电脑后的日常流程

1. 打开 WSL，插入开发板。
2. Windows PowerShell 执行（通常无需管理员）：

   ```powershell
   usbipd list
   usbipd attach --wsl --busid 5-3
   ```

3. WSL 执行 `ls -l /dev/ttyACM*`，确认实际端口后上传。

   ```bash
   ~/.platformio/penv/bin/pio run -e fishbot -t upload
   ```

安装、组权限和项目配置会保留。`bind` 通常会保留；`attach` 在电脑重启、
USB 拔插或 WSL 重启后可能需要重做。换 USB 插口时重新确认 BUSID 和共享状态。

## 6. 常见问题

- **`Permission denied`**：检查 `id -nG` 是否包含 `dialout`，以及设备实际所属组。
  已设置组但 VS Code 仍失败时，重新启动 WSL 会话，使旧进程获得新权限。
- **端口不存在**：检查 Windows 的 `usbipd list` 是否为 `Attached`，必要时重新 attach；
  WSL 中确认端口是否变成 `/dev/ttyACM1`，同步修改两个端口配置。
- **端口被占用**：关闭串口监视器和其他使用该设备的程序。
- **一直 `Connecting...`**：按住 BOOT，按下并松开 RESET/EN，再松开 BOOT，然后上传。
  原生 USB 可能重新枚举，需重新检查 BUSID、attach 状态和串口名称。
  上传完成后如未运行，按一下 RESET/EN。
- **只有 `ESP-ROM...`、`load...`、`entry...`**：这是启动日志，不是上传失败证据；
  看上传终端是否为 `SUCCESS`，并检查 CDC 配置、监视端口和程序输出。

## 7. 后续 micro-ROS

建议保留 WSL 作为 ROS 2、micro-ROS 构建和 Agent 的环境。
使用串口传输时，Agent 也需要 USB 转接和串口访问权限；
使用 Wi-Fi/UDP 时，Agent 无需访问 USB，但需配置 ESP32 到 WSL 的网络可达性。
USB 烧录与 micro-ROS 运行时传输是两个独立环节。

## 参考资料

- [微软：连接 USB 设备到 WSL](https://learn.microsoft.com/en-us/windows/wsl/connect-usb)
- [PlatformIO：ESP32-S3-DevKitC-1](https://docs.platformio.org/en/latest/boards/espressif32/esp32-s3-devkitc-1.html)
- [PlatformIO：上传端口](https://docs.platformio.org/en/latest/projectconf/sections/env/options/upload/upload_port.html)
- [PlatformIO：监视器波特率](https://docs.platformio.org/en/latest/projectconf/sections/env/options/monitor/monitor_speed.html)
- [Espressif：USB CDC](https://docs.espressif.com/projects/arduino-esp32/en/latest/tutorials/cdc_dfu_flash.html)
- [micro-ROS PlatformIO](https://github.com/micro-ROS/micro_ros_platformio)
