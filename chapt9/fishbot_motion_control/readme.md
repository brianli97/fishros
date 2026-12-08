# fishbot_motion_control

## TB6612FNG 电机驱动接线

本工程使用 ESP32-S3，通过 TB6612FNG 驱动两个电机，程序见 [src/main.cpp](src/main.cpp)。
代码通过方向引脚控制转向，通过 LEDC 在独立 PWM 引脚上调速，无需 `Esp32McpwmMotor` 库。

| TB6612FNG 引脚 | 连接位置 | 作用 |
| --- | --- | --- |
| VCC | ESP32-S3 的 3.3V | 逻辑电源 |
| VM | 外部 12V 电源正极 | 电机电源 |
| GND（所有地端） | 外部电源负极、ESP32-S3 GND | 必须共地 |
| STBY | GPIO4 | 高电平使能，低电平待机 |
| AIN1 | GPIO5 | 电机 A 方向 |
| AIN2 | GPIO6 | 电机 A 方向 |
| PWMA | GPIO7 | 电机 A PWM 调速 |
| BIN1 | GPIO15 | 电机 B 方向 |
| BIN2 | GPIO16 | 电机 B 方向 |
| PWMB | GPIO17 | 电机 B PWM 调速 |
| AO1、AO2 | 电机 A 的两根电源线 | 电机 A 输出 |
| BO1、BO2 | 电机 B 的两根电源线 | 电机 B 输出 |

GPIO 编号指芯片 GPIO 编号，不是排针序号。外部 12V 电源仅连接 VM，不能接到 ESP32-S3 的 3.3V 引脚；电机需适配该供电电压。

程序使用 5 kHz、8 位 PWM，速度参数范围为 `-255～255`：正值正转，负值反转，绝对值表示 PWM 占空比大小，零表示停止。
实际转向取决于电机两根线的连接顺序。
`stopMotors()` 会将 STBY 拉低，使两个电机进入待机；再次驱动前需将 STBY 拉高。

当前演示循环：正转 2 秒 → 待机 0.5 秒 → 反转 2 秒 → 待机 2 秒。

