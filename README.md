# WP Smart 串口底盘

ESP32-S3 通过 UART 与 `smart_bringup` 通讯，承载双差动电机控制、码盘、MPU-60x0 原始 IMU 和 YDLIDAR X2N 雷达数据。

## 目录

- `firmware/smart_esp32_serial/`：底盘的 Arduino 固件。
- `smart_bringup/`：底盘串口驱动、协议、参数、启动文件及测试。
- `smart_description/`：机器人模型。
- `smart_tutorials/`：机器人例子程序，诸如雷达、IMU、SLAM 建图与 Nav2 导航等。
- `docs/`：[串口协议](docs/serial_protocol.md)与[底盘参数](docs/小车物理参数.md)。

## USB 与接线

底盘使用两个 USB 接口，职责如下；设备编号可能随插拔顺序变化：

| 用途 | 设备类型 | USB 标识 |
| --- | --- | --- | --- |
| 烧录、115200 调试日志 | `ttyUSB` | CP2102 `10c4:ea60` |
| 底盘通讯、460800 8N1 | `ttyACM` | WCH `1a86:55d4` |

`create_udev_rule.sh` 安装底盘通讯口规则；雷达与 IMU 共用该串口，无需单独的雷达设备映射。

### 安装底盘 udev 规则

`smart_bringup/udev/smart_base.rules` 按 WCH 的厂商 ID `1a86`、产品 ID `55d4` 匹配 `ttyACM` 通讯口，生成 `/dev/smart_base` 设备别名。

从工作空间根目录执行：

```bash
# 安装时输入 sudo 密码
sudo src/wp_smart/smart_bringup/scripts/create_udev_rule.sh
```

脚本将规则复制到 `/etc/udev/rules.d/99-smart-base.rules`（覆盖同名文件），然后重载 udev、刷新 tty 设备并等待处理完成。重新连接底盘后可用 `ls -l /dev/smart_base` 检查别名。

| 功能 | ESP32-S3 引脚 |
| --- | --- 
| 左/右 DRV8870 IN1、IN2 | 11、12 / 13、14 |
| 左/右码盘 A、B | 4、5 / 6、7 
| 通讯 UART1 TX、RX | 17、18，连接转换器 RX、TX，双方共地 
| X2N UART2 RX、TX / 电机 PWM | 47、48 / 21 
| IMU、OLED 共用 I²C SDA、SCL | 9、10；IMU `0x68`、OLED `0x3C` |
| 电池 ADC | 8 
| WS2812B 灯带数据（6 颗，GRB、800 Kbps） | 45，经板载电平转换连接 DIN |

## 编译与烧录

以下命令从包含 `src/wp_smart` 的 colcon 工作空间根目录执行。使用 ROS 2 Humble。

```bash
rosdep install --from-paths src/wp_smart --ignore-src -r -y
colcon build --symlink-install --packages-up-to smart_tutorials
source install/setup.bash

arduino-cli lib install 'Adafruit NeoPixel@1.15.5'
read -r -p '烧录串口设备路径: ' FLASH_PORT
arduino-cli compile --fqbn esp32:esp32:esp32s3:UploadSpeed=115200,PSRAM=disabled \
  src/wp_smart/firmware/smart_esp32_serial
arduino-cli upload --port "$FLASH_PORT" \
  --fqbn esp32:esp32:esp32s3:UploadSpeed=115200,PSRAM=disabled \
  src/wp_smart/firmware/smart_esp32_serial
```

## 启动与数据检查

```bash
ros2 launch smart_bringup bringup.launch.py

ros2 topic hz /scan
ros2 topic hz /imu/data_raw
ros2 topic echo /encoder_counts
ros2 topic echo /diagnostics
```

### USB 摄像头与底盘一起启动

`camera_bringup.launch.py` 同时启动 `bringup.launch.py` 和 `usb_cam`，默认选择 `video0`，使用 MJPEG 转 RGB、640×480，请求帧率 30 FPS。实际帧率取决于摄像头、曝光和主机负载。先安装驱动依赖：

```bash
sudo apt install ros-humble-usb-cam
```

构建并加载工作空间后执行：

```bash
ros2 launch smart_bringup camera_bringup.launch.py
```

此 launch 已启动底盘，不要再单独运行 `bringup.launch.py`。`port`、`baud_rate`、`enable_cmd_vel_timeout`、IMU 及模型参数沿用底盘入口。

底盘未连接或已由其他 launch 启动时，使用 `start_base:=false` 只启动摄像头：

```bash
ros2 launch smart_bringup camera_bringup.launch.py start_base:=false
```

通过 `camera_device` 选择目标相机。默认 `video0` 不按厂商筛选设备。

默认图像话题为 `/camera/image_raw`，内参话题为 `/camera/camera_info`；在 RViz 中添加 **Image** 显示并选择图像话题即可预览。也可运行 `ros2 run rqt_image_view rqt_image_view`。

可覆盖 `camera_device`、`camera_namespace`、`camera_frame_id`、`camera_width`、`camera_height`、`camera_framerate`、`camera_pixel_format` 和 `camera_info_url`。更换设备时选择其 `video-index0` 图像接口；`camera_info_url` 用于加载相机标定 YAML。尚未标定时，驱动可能提示标定文件不存在，仍可预览图像，此时 `camera_info` 不含有效标定内参。图像默认使用 `camera_optical_frame`，需要视觉定位或投影时应补充实测安装变换和相机内参。

### 雷达 RViz 与 IMU 终端显示

# 启动串口驱动、机器人模型，并用 RViz 点样式显示雷达 /scan

加载环境

```bash
source install/setup.bash
```

分别使用：

```bash
# 启动串口驱动、机器人模型，并用 RViz 点样式显示雷达 /scan
ros2 launch smart_bringup scan_rviz.launch.py

# 启动串口驱动、机器人模型，在当前终端显示 IMU 角度（单位：度）
ros2 launch smart_bringup imu_console.launch.py
```

### ROS 接口与底盘参数

| 接口 | 内容 |
| --- | --- |
| `/cmd_vel` | `Twist`：前进 m/s、左转 rad/s；限幅 0.5 m/s、2.5 rad/s |
| `/encoder_counts` | `Int32MultiArray`：左、右原始累计计数；右轮前进通常为负 |
| `/odom`、TF | 码盘积分；右轮符号由参数修正；未融合 IMU |
| `/imu/data_raw` | m/s²、rad/s；保留重力和传感器偏置，姿态不可用 |
| `/imu/data` | 主机 Madgwick 姿态四元数、零偏校正角速度；航向为相对值 |
| `/scan` | Reliable、深度 10；`laser_scan_link` 中后 0°、右 90°、前 180°、左 270°，450 槽 |
| `/battery_state`、`/diagnostics` | 电压估计、通讯统计及数据新鲜度 |

### 速度保持与超时刹车开关

驱动、`smart_base.yaml` 和 `bringup.launch.py` 的 `enable_cmd_vel_timeout` 默认均为 `false`，即关闭 ROS 指令超时刹车：

- 收到有效 `/cmd_vel` 后保留最后的线速度、角速度。
- ESP32 的串口指令超时保护为 3 秒，1 Hz 重发会持续更新其期限。即使 ROS 速度发布者停止，只要驱动继续运行且串口连通，底盘仍保持最后速度，需显式发送零速才能停车。
- `enable_cmd_vel_timeout:=true` 时，主机超过 `cmd_vel_timeout`（默认 3.0 秒）未收到新指令后发送零速，按 `command_rate`（默认 50 Hz）发送控制帧。

```bash
# 默认：关闭超时刹车，最后速度每秒重发
ros2 launch smart_bringup bringup.launch.py
# 开启主机指令超时刹车
ros2 launch smart_bringup bringup.launch.py enable_cmd_vel_timeout:=true
```

ESP32 上电时车轮保持零速，GPIO21 的雷达 PWM 为 0。收到有效串口速度帧（包括零速）后，雷达 PWM 输出 110/255（10 kHz，LEDC 通道 4）；满 3 秒未收到有效速度帧时关闭雷达转动，收到新帧后恢复。显式 `0x02` 停止帧同时关闭雷达转动。

### 雷达角度与屏幕状态

串口驱动将修正后的 X2N 原始角度变换为 `(-原始角度) mod 360°`。`/scan` 的 `angle_min=0`，以车尾为 0°，右侧 90°、车头 180°、左侧 270°。

板载 SSD1306 OLED 状态页（128×64，I²C 地址 `0x3C`）显示如下内容，数值为示例：

```text
WP-SMART 2026121101
BAT:11.80V
FRONT:1.23m
L ENC:123456
R ENC:-123456
IMU:OK    LIDAR:OK
```

- 首行显示 `WP-SMART` 和 `FIRMWARE_VERSION` 固件版本号，与串口状态帧和启动日志使用同一版本宏；以后更新版本宏即可同步屏幕显示，不是实时时钟。
- 第二行显示 GPIO8 采样的电池电压；无有效电压时显示 `BAT:--V`。电压分压校正需实测核对。
- `FRONT` 是以雷达为起点、车头方向 ±5° 内的最近有效距离，过滤 0.24–10 m 以外的回波。仅使用完整有效扫描；该扇区没有回波或扫描超过 1 秒未更新时显示 `--`。雷达转动期间由固件直接更新，无需 ROS 订阅。
- 左右码盘显示与 `/encoder_counts` 一致的原始有符号累计计数。
- 最后一行是 IMU 状态与雷达状态。
- 状态页每 500 ms 取样一次，每次主循环最多发送 16 字节像素。

IMU 使用 [InvenSense MPU-60x0 寄存器说明](https://www.electrokit.com/upload/product/41013/41013621/RM-MPU-60xxA_rev_4.pdf) 的量程换算。IMU 时间戳为主机收包时刻。

## WS2812B 灯带

固件通过 GPIO45 控制 6 颗 WS2812B，亮度上限为 32/255。上电等待指令和指令超时后，按红、黄、绿、青、蓝、品红循环呼吸，每 2 秒平滑过渡到下一种颜色，保留非零亮度，不出现全灭间隔；正常零速或显式停止保持蓝色呼吸。前进绿色全亮。左右转向显示对应方向累积流水，后退转向为红色，前进转向和原地转向为黄色，每 100 ms 增加一颗，全亮后全灭 100 ms 再循环，完整周期 0.7 秒；直线后退红色亮 1 秒、灭 1 秒。

灯效使用有效速度指令，不使用码盘实测速度。沿用驱动的速度保活机制，停止发布 `/cmd_vel` 不等于进入停车灯效。灯珠暂按 0 在车辆左侧、5 在右侧排列；若方向相反，将 `ws2812_led.h` 中的 `WS2812_REVERSE_ORDER` 改为 `true`。主循环非阻塞更新，不修改串口协议、不使用 LEDC。接口、阈值和测试方法见 [灯带说明](docs/ws2812_led.md)。

## SLAM 建图与导航

建图：
```bash
ros2 launch smart_tutorials slam.launch.py
```

保存地图：
```bash
# 建图期间另开终端保存地图
ros2 run nav2_map_server map_saver_cli -f src/wp_smart/smart_tutorials/maps/map
```

导航：
```bash
ros2 launch smart_tutorials navigation.launch.py
```

导航默认加载 `smart_tutorials/maps/map.yaml`，可用 `map` 参数切换地图。无需图形界面时加 `use_rviz:=false`。建图和导航应分别运行。参数和完整流程见 [smart_tutorials/README.md](smart_tutorials/README.md)。

## 测试

```bash
colcon test --packages-select smart_bringup smart_description
colcon test-result --verbose
```

测试覆盖协议解析、扫描组装与 TF、码盘里程计、超时刹车、1 Hz 指令保持、重连清零、IMU 融合、OLED 数据处理及 udev 安装。串口联动测试使用伪终端；固件辅助逻辑测试会编译主机侧 C++ 程序。
