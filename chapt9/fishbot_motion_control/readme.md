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

程序使用 5 kHz、8 位 PWM，PWM 指令范围为 `-255～255`：正值正转，负值反转，绝对值表示 PWM 占空比大小，零表示停止。
实际转向取决于电机两根线的连接顺序。
`stopMotors()` 会将 STBY 拉低，使两个电机进入待机；再次驱动前需将 STBY 拉高。

目标速度来自 `/cmd_vel`（`geometry_msgs/msg/Twist`）：`linear.x` 单位 m/s，`angular.z` 单位 rad/s。启动时静止，超过 500 ms 未收到有效指令时停车。
两路 PWM 由各自 PID 计算，范围为 -255～255。

## 霍尔编码器接线

程序中电机 A 对应左电机，电机 B 对应右电机。

| 电机线号 | 功能 | 左电机接线 | 右电机接线 |
| --- | --- | --- | --- |
| 2 | 编码器 GND | ESP32 GND | ESP32 GND |
| 3 | C1 / 编码器 A 相 | GPIO10 | GPIO12 |
| 4 | C2 / 编码器 B 相 | GPIO11 | GPIO13 |
| 5 | 编码器电源正极 | ESP32 3.3V | ESP32 3.3V |

使用 `Esp32PcntEncoder` 库读取两路编码器，左、右电机分别使用 PCNT 单元 0、1。
使用 `millis()` 定时测速和更新 PID。

## 编码器速度换算

| 参数 | 当前取值 | 代码常量 |
| --- | --- | --- |
| 车轮直径 | 65 mm | `WHEEL_DIAMETER_MM` |
| 减速箱输出轴每圈计数 | 约 2024 ticks，两路暂使用相同值 | `TICKS_PER_REV` |
| 测速周期 | 50 ms，计算时使用实际经过时间 | `SPEED_SAMPLE_MS` |
| 串口打印周期 | 100 ms，波特率 115200 | `SPEED_PRINT_MS` |

2024 ticks/圈是当前实测近似值，已包含当前编码器读取方式的计数倍频，不需要再乘倍频或减速比。

```text
每计数距离 MM_PER_TICK = π × 65 ÷ 2024 ≈ 0.10089 mm/计数
速度（mm/s）= 计数差 × MM_PER_TICK × 1000 ÷ 实际采样间隔 ms × ENCODER_SIGN
```

串口输出示例（数值仅作格式示例）：

```text
Left target=41.2 speed=40.0 PWM=100 | Right target=58.8 speed=57.0 PWM=98 (mm/s)
```

速度方向通过 `ENCODER_SIGN` 校正，当前左右轮均为 `-1`；装车后需确认正向 PWM 对应正向测速。
当前未安装车轮，输出的是按 65 mm 轮径换算的理论轮缘线速度；装车后无打滑时才可作为对应车轮的行驶速度。
后续更换轮径或重新标定每圈计数时，应同步修改代码常量。


## PID 转速控制

`loop()` 持续调用 `motorSpeedControl()`。函数先记录计数和时间基准，之后每隔至少 50 ms 计算两路实际速度，将目标与反馈传入独立 PID，并把输出作为带方向的 PWM。目标为零时清除积分并待机。

左右轮目标速度由逆解写入 `targetMmps`，`PID_KP`、`PID_KI`、`PID_KD` 设置增益。当前初始值为 300、10、0，仅用于开始调试，尚未经过实机整定。
目标和反馈在传入 PID 前均除以 1000，转换为 m/s，以沿用原有增益和积分限幅。
PID 使用离散公式 `Kp × error + Ki × sum(error) + Kd × (error - lastError)`，积分和微分没有显式乘除时间，因此参数与 50 ms 调用周期相关，改变周期后需要重新整定。PID 输出限幅，累计误差也有限幅，但目前没有完整的输出饱和抗积分策略。

先架空测试，并确认正向 PWM 对应的反馈速度为正。如果某路反向，将 `ENCODER_SIGN` 对应项变号，否则会形成正反馈。该配置对齐的是电机指令方向，车体前进方向仍需装车后校准。

## 逆运动学控制

初始化参数（长度统一用 mm）：

```cpp
kinematics.set_wheel_distance(175.0f); // 左右轮中心间距
kinematics.set_motor_param(0, MM_PER_TICK, ENCODER_SIGN[0]); // 左轮每计数距离
kinematics.set_motor_param(1, MM_PER_TICK, ENCODER_SIGN[1]); // 右轮每计数距离
```

`loop()` 中先逆解，再进行速度闭环控制：

```cpp
kinematics.kinematic_inverse(target_linear_speed, target_angular_speed,
                             targetMmps[0], targetMmps[1]);
motorSpeedControl();
```

公式：左轮速度 = 线速度 − 角速度 × 轮距 / 2，右轮速度 = 线速度 + 角速度 × 轮距 / 2。
线速度单位为 mm/s，角速度单位为 rad/s，结果为 mm/s。当前参数对应左轮 `41.25 mm/s`、右轮 `58.75 mm/s`。

通过 `/cmd_vel` 指令控制运动：角速度为零时直行；线速度为零、角速度非零时原地转向；两者为零时停止。
控制流程：线速度/角速度 → 逆解 → 左右轮目标速度 → 编码器反馈 + PID → PWM。
`motorSpeedControl()` 每 50 ms 调用 `Kinematics::update_motor_speed()`，统一更新编码器轮速和里程计，再通过 `get_motor_speed()` 将同一份反馈交给 PID。首次采样仅建立时间和计数基准。
里程计通过 `get_odom()` 读取：`x/y` 单位 m，`angle` 单位 rad，线速度单位 m/s，角速度单位 rad/s；位置使用中点朝向近似积分，会随打滑和参数误差产生漂移。

## Windows 10 + WSL NAT 连接 micro-ROS Agent

通过工程中的 [udp_relay.py](udp_relay.py) 转发：`ESP32 → Windows UDP 8888 → WSL Agent`。

### 首次配置（只做一次）

1. ESP32 与电脑连接同一 Wi-Fi。固件填写 **Windows 的 Wi-Fi IPv4**（用 Windows `ipconfig` 查看）：

   ```cpp
   agent_ip.fromString("192.168.31.233");
   ```

   `set_microros_wifi_transports(...)` 的端口使用 `8888`；`platformio.ini` 配置 `board_microros_transport = wifi`。修改后编译并上传。

2. Windows 安装 Python 3，在 PowerShell 用 `py -3 --version` 确认可用。

3. 在 **管理员 PowerShell** 放行 UDP 8888（重启后仍有效，不要重复添加）：

   ```powershell
   New-NetFirewallRule -DisplayName "micro-ROS UDP Relay 8888" -Direction Inbound -Action Allow -Protocol UDP -LocalPort 8888 -RemoteAddress LocalSubnet
   ```

### 每次启动（按顺序执行）

**1. WSL 终端：启动 Agent**

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
source ~/ros2/chapt9/fishbot_ws/install/setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v6
```

**2. Windows PowerShell 或 CMD：启动中继，保持窗口开启**

```powershell
py -3 "//wsl.localhost/Ubuntu-22.04/home/brian/ros2/chapt9/fishbot_motion_control/udp_relay.py" --distro Ubuntu-22.04
```

此命令已在本机验证；脚本自动获取 WSL IP。其他电脑需修改发行版名称及工程路径，发行版名称可用 `wsl -l -q` 查看。

**3. 重启 ESP32**

中继显示 `ESP32 endpoint: ...`，Agent 出现客户端会话日志，表示连接成功。仅显示 `running... port: 8888` 表示 Agent 正在等待连接。

### 连不上时

- 中继无 `ESP32 endpoint`：检查 Wi-Fi、固件中的 Windows IP 和防火墙。
- 中继收到数据但 Agent 无会话：在 WSL 执行 `sudo tcpdump -ni any udp port 8888`，检查是否收到数据。
- WSL 重启后：重新启动 Agent 和中继。
- Windows Wi-Fi IP 变化后：更新固件中的 `agent_ip` 并上传。

中继适用于单块 ESP32；按 Ctrl+C 停止。

## /cmd_vel 控制测试

先架空车轮，确认 Agent 和中继已连接，再以 10 Hz 发送低速前进指令：

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}, angular: {z: 0.0}}"
```

按 Ctrl+C 停止发布后，500 ms 超时触发目标归零，下一次控制更新（最多约 50 ms）撤销驱动，电机滑行停止。
回调仅保存指令，`loop()` 读取同步快照并统一逆解、测速、更新里程计和 PID。当前尚未实现 Agent 自动重连，初始化失败时需查看串口错误并重启 ESP32。
