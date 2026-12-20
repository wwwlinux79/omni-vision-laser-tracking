# 基于三轮全向底盘与单轴云台的移动视觉激光追踪系统

小车用 Raspberry Pi 4B 和 OV5647 摄像头识别 ArUco 靶标，通过三轮全向底盘调整水平方向、通过单轴舵机调整俯仰。当前版本为 **V4**，静态追踪改用多线程双轴 PID 控制，新增边横移边追踪的往返演示。V3 的三种动态路线仍可使用，小车会在走完路线后停车，再原地搜索和对准靶标。

手机浏览器可以在局域网内通过摇杆驾驶，也可以一键启动静态追踪、移动追踪或三种动态路线。[手机遥控](#手机遥控)

[演示视频](#演示视频) · [整车与硬件](#整车与硬件) · [项目架构](#项目架构) · [运行命令](#运行命令) · [手机遥控](#手机遥控) · [参数与校准](#参数与校准) · [实车标定结果](#实车标定结果)

## 演示视频

### V4 · 当前版本

| 模式 | 演示 |
| --- | --- |
| 静态追踪 · 原地对准 | [原静态追踪](assets/demo/v4/静态追踪/原静态追踪.MOV) · [改进静态追踪](assets/demo/v4/静态追踪/改进静态追踪.MOV) |
| 移动追踪 · 横移往返时追踪固定靶标 | [移动追踪](assets/demo/v4/移动追踪/移动追踪.MOV) |

### V3 · 历史演示

| 模式 | 演示 |
| --- | --- |
| 基本功能 | [向左横移](assets/demo/v3/基本功能/左平移.mp4) · [向右横移](assets/demo/v3/基本功能/右平移.mp4) |
| 动态追踪 · 直行后原地追踪 | [直行偏左](assets/demo/v3/动态追踪/直行偏左.mp4) · [直行偏右](assets/demo/v3/动态追踪/直行偏右.mp4) |
| 动态追踪 · 直行加横移后原地追踪 | [直行加左横移](assets/demo/v3/动态追踪/直行%2B左横移.mp4) · [直行加右横移](assets/demo/v3/动态追踪/直行%2B右横移.mp4) |

### V1、V2 · 历史演示

| 版本 | 底盘与云台 | 静态追踪 | 动态追踪 | 移动靶追踪 |
| --- | --- | --- | --- | --- |
| [V1](assets/demo/v1/) | [底盘](assets/demo/v1/基本功能/基本功能地盘demo.mp4) · [舵机](assets/demo/v1/基本功能/舵机demo.mp4) | [1](assets/demo/v1/静态追踪/静态追踪demo1.mp4) · [2](assets/demo/v1/静态追踪/静态追踪demo2.mp4) · [3](assets/demo/v1/静态追踪/静态追踪demo3.mp4) · [4](assets/demo/v1/静态追踪/静态追踪demo4.mp4) | [演示](assets/demo/v1/动态追踪/动态追踪demo.mp4) | [演示](assets/demo/v1/移动靶追踪/移动靶追踪demo.mp4) |
| [V2](assets/demo/v2/) | — | [1](assets/demo/v2/静态追踪1.mp4) · [2](assets/demo/v2/静态追踪2.mp4) · [3](assets/demo/v2/静态追踪3.mp4) · [4](assets/demo/v2/静态追踪4.mp4) | [1](assets/demo/v2/动态追踪1.mp4) · [2](assets/demo/v2/动态追踪2.mp4) | [演示](assets/demo/v2/移动靶追踪.mp4) |

## 整车与硬件

<p align="center">
  <img src="assets/outlook/outlook1.jpg" width="290" alt="三轮全向追踪小车侧前方，可见车壳、全向轮和俯仰云台">
  &nbsp;
  <img src="assets/outlook/outlook2.jpg" width="290" alt="三轮全向追踪小车另一侧，可见摄像头与激光模块支架">
</p>

### 材料清单

| 部件 | 规格 | 数量 |
| --- | --- | ---: |
| 上位机 | Raspberry Pi 4B（2 GB） | 1 |
| 底盘控制板 | RP2040-Zero，运行 MicroPython | 1 |
| 电机和轮组 | 6 V N20 减速电机（150∶1），58 mm 全向轮 | 各 3 |
| 电机驱动 | DRV8833 双路模块，使用其中三路 | 2 |
| 摄像头 | OV5647，15 针 CSI 排线 | 1 |
| 俯仰舵机 | MG90S | 1 |
| 激光与开关 | 红色点状激光模块、3.3 V 兼容 MOS 开关 | 各 1 |
| 供电 | 2S 锂电池与充电器、树莓派 5.1 V 降压模块、MP1584EN 电机降压模块 | 各 1 |
| 机械结构 | 车壳、中层板、舵机舱顶盖、相机与激光托架 | 各 1 |

原材料清单记录的合计为 **336.03 元**。已备件、选配件和各项价格见原图。[完整材料清单](assets/hardware/bill-of-materials.png)

<p align="center">
  <img src="assets/hardware/bill-of-materials.png" width="500" alt="完整材料清单，含型号、数量和记录价格">
</p>

3D 打印结构的 STEP 模型也在仓库内。[车壳](assets/.step/S1_车壳.step) · [中层板](assets/.step/S2_中层板.step) · [带舵机舱顶盖](assets/.step/S3_顶盖_带舵机舱.step) · [相机与激光托架](assets/.step/S4_相机激光托架.step)

### 接线图

<p align="center">
  <a href="assets/hardware/wiring-diagram.png"><img src="assets/hardware/wiring-diagram.png" width="740" alt="整机接线图，含电源分配、三轮底盘、树莓派、摄像头、舵机和激光开关"></a>
</p>

| 接口 | 接线 |
| --- | --- |
| 摄像头 | OV5647 通过 CSI 排线连接 Raspberry Pi 4B |
| 底盘串口 | Raspberry Pi USB-A → RP2040-Zero USB-C |
| 电机 1、2、3 | RP2040 的 `GP0/GP1`、`GP2/GP3`、`GP4/GP5` 经两块 DRV8833 驱动 |
| 俯仰信号 | Raspberry Pi `BCM18`（物理 12 脚）→ MG90S 信号线 |
| 激光开关 | Raspberry Pi `BCM17`（物理 11 脚）→ MOS 开关控制输入 |
| 电源 | 接线图标出树莓派 5.1 V、电机 6 V、舵机与激光 5 V 支路，各支路共地 |

接线图将舵机和激光画在 5 V UBEC 支路，原材料表将独立舵机降压模块标为未使用。这一路以实车接线为准。[高清接线图](assets/hardware/wiring-diagram.png)

## 项目架构

```mermaid
flowchart LR
    Phone["手机浏览器"] -->|局域网 HTTP| Pi
    Camera["OV5647 摄像头"] -->|CSI| Pi["Raspberry Pi 4B<br/>Picamera2 · OpenCV ArUco · Python"]
    Pi -->|USB 串口| Pico["RP2040-Zero<br/>MicroPython · 三轮 PWM"]
    Pico --> Driver["两块 DRV8833"]
    Driver --> Wheels["三只 N20 电机与全向轮"]
    Pi -->|BCM18| Servo["MG90S 俯仰舵机"]
    Pi -->|BCM17| Switch["MOS 开关与激光模块"]
```

| 目录 | 主要职责 |
| --- | --- |
| [基本功能](基本功能/) | `control.py` 提供底盘、舵机、摄像头和激光的独立调试。左右横移的补偿也由这里维护。 |
| [静态追踪](静态追踪/) | `laser_aiming.py` 定义双轴 PID，`parallel_static.py` 在主线程识别靶标，分别用两个线程控制底盘转向和云台俯仰。 |
| [移动追踪](移动追踪/) | `demo.py` 将横移与转向合成三轮指令，`feedback.py` 负责采集图像、传递最新检测结果与控制俯仰。 |
| [PWM 测试](pwm_test.py) | 手动测试八个平移方向和两个原地旋转方向的起步占空比。 |
| [动态追踪](动态追踪/) | `laser_aiming.py` 执行路线、记录靶标位置、停车后搜索并对准。横移段复用基本功能的校准。 |
| [手机控制](手机控制/) | `server.py` 通过局域网提供手机遥控网页，连续控制底盘或启动现有追踪程序。 |
| [assets](assets/) | `demo/v1` 至 `demo/v4` 存放各版视频，`outlook` 存放整车照片，`hardware` 存放接线图和材料清单，`.step` 存放结构模型，`calibration` 存放实车标定图和数据。 |

基本功能、静态追踪和动态追踪目录中的 `vision_tracking.py` 负责图像采集和标记识别，`pico_control.py` 负责三路电机输出，`laser_control.py` 负责激光开关。 移动追踪复用动态追踪目录中的相机与硬件接口。

### V4 移动追踪流程

1. 小车从中心正对固定靶标，倒计时 3 秒后连续确认标记，再开启激光并调整初始姿态。
2. 从中心向右约 1 米，向左约 2 米到另一端，最后向右约 1 米回到中心。横移途中，底盘同时调整朝向，舵机独立调整俯仰。
3. 丢标或画面过期时关光停车。重新识别并满足恢复条件后继续剩余行程。连续丢标 1.5 秒、单次暂停达到 4 秒或运行超过 35 秒时结束。

路线按时间估算位移，没有轮速编码器反馈。程序追踪的是标记中心相对图像参考点的偏差，未直接测量激光落点。

### V3 动态追踪流程

1. 摄像头启动，激光关闭。倒数 3 秒后直行，默认 1.5 秒。小车按路线移动，相机记录靶标的初始位置、最近位置和偏移趋势。
2. 如果指定横移，直行完成后先停车 0.2 秒，再单独向左或向右横移。路线全部完成后停车，点亮激光并进入原地追踪。
3. 丢标时增强画面对比度后重试。若画面边缘有疑似标记，利用裁切方向辅助搜索。水平方向可显式指定，也可由画面边缘或此前的位置趋势判断，之后沿选定方向搜索。
4. 在 `640×480` 画面中对准 `(340, 240)`，即画面中心偏右 20 像素。水平与垂直误差均在 ±8 像素内并保持 0.4 秒后结束，激光随程序退出关闭。

## 环境准备

运行环境为 Raspberry Pi 4B 和 Raspberry Pi OS。RP2040-Zero 需刷入 MicroPython，并用支持数据传输的 USB 线连接上位机，代码通过串口下发底盘控制。以下命令从仓库根目录执行。摄像头依赖通过系统包安装，虚拟环境使用系统 Python 包。[Picamera2 安装文档](https://github.com/raspberrypi/picamera2#installation)

```bash
sudo apt update
sudo apt install python3-venv python3-picamera2 python3-opencv python3-gpiozero python3-lgpio
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install pyserial mpremote pigpio
python -c 'import cv2; from picamera2 import Picamera2; print(cv2.aruco.DICT_4X4_50)'
```

俯仰控制依赖 `pigpiod`。安装后用以下命令启动本机服务，并查看摄像头和串口设备。串口号以实际输出为准。[pigpio 安装说明](https://abyz.me.uk/rpi/pigpio/download.html)

```bash
pgrep -x pigpiod >/dev/null || sudo pigpiod -l
rpicam-hello --list-cameras
ls /dev/ttyACM*
```

靶标使用下方的 `DICT_4X4_50` ArUco 标记，默认 ID 为 `0`。更换靶标时通过 `--marker-id` 指定对应编号。打印时保留标记周围的白边。[标记原图](assets/marker.png)

<p align="center">
  <img src="assets/marker.png" width="200" alt="DICT_4X4_50 ArUco 靶标，ID 0">
</p>

## 运行命令

在仓库根目录启用虚拟环境后运行。下方以 `/dev/ttyACM0` 为例。开始追踪时给底盘留出活动空间，激光朝向靶面，避免照射人眼及反光面。按 `Ctrl+C` 可结束运行。

### 基本功能 · 单独测试底盘和云台

```bash
# 左右横移各 1 秒，根据需要运行其中一条
python 基本功能/control.py strafe --direction left --port /dev/ttyACM0 --seconds 1
python 基本功能/control.py strafe --direction right --port /dev/ttyACM0 --seconds 1

# 直行 1 秒、测试底盘各方向、测试俯仰、查看标记识别
python 基本功能/control.py forward --port /dev/ttyACM0 --seconds 1
python 基本功能/control.py motion-test --port /dev/ttyACM0
python 基本功能/control.py tilt --pitch-us 1000
python 基本功能/control.py observe --marker-id 0

# 停车状态下单独测试激光开关，亮 3 秒
python 基本功能/control.py laser-test --port /dev/ttyACM0 --no-camera --light-seconds 3
```

### 静态追踪 · 从当前位置原地追踪

```bash
python 静态追踪/control.py laser-aim \
  --port /dev/ttyACM0 --marker-id 0 --pitch-us 1050 --speed 0.6
```

激光在静态追踪期间常亮，按 `Ctrl+C` 后关闭。

也可以用启动脚本自动选取第一个 `/dev/ttyACM*` 设备。

```bash
bash 静态追踪/start_laser_aim.sh --marker-id 0 --pitch-us 1050 --speed 0.6
```

### 移动追踪 · 横移往返

```bash
python 移动追踪/demo.py --port /dev/ttyACM0 --marker-id 0
```

首次测试建议断开激光供电，确认左右两侧都有足够空间。可先在 `移动追踪/demo.py` 中缩短 `DISTANCE_M` 做短距离试跑。

### PWM 测试 · 手动测量起步占空比

先关闭手机遥控服务，释放 Pico 串口。默认串口和单次动作时长由脚本中的 `PORT`、`PULSE_MS` 设置。

```bash
python pwm_test.py
```

按菜单输入方向编号，可在空格后指定本次最大通道占空比。例如 `3 45` 表示向右横移，三轮按比例分配，最大绝对占空比为 45%。按回车确认一次动作，输入 `q` 退出。

### 动态追踪 · 直行或直行加横移

```bash
# 直行 1.5 秒，停车后原地追踪
./动态追踪/start_laser_aim.sh --port /dev/ttyACM0 --marker-id 0 --pitch-us 1000 --seconds 1.5

# 直行 1.5 秒，左横移 1 秒，停车后原地追踪
./动态追踪/start_laser_aim.sh --port /dev/ttyACM0 --marker-id 0 --pitch-us 1000 --seconds 1.5 --left-seconds 1

# 直行 1.5 秒，右横移 1 秒，停车后原地追踪
./动态追踪/start_laser_aim.sh --port /dev/ttyACM0 --marker-id 0 --pitch-us 1000 --seconds 1.5 --right-seconds 1
```

`--seconds` 设置直行时长。横移选项 `--left-seconds` 和 `--right-seconds` 任选其一。已知靶标丢失后的方向时，可加 `--search-direction left` 或 `--search-direction right`。运行 `./动态追踪/start_laser_aim.sh --help` 查看全部参数。

## 手机遥控

<p align="center">
  <img src="assets/web/mobile-control.png" width="400" alt="手机遥控网页，包含圆形摇杆、顺逆时针旋转、静态追踪、三条动态追踪路线和停止按钮">
</p>

上图为 V3 界面。V4 在「动态追踪」下新增「移动追踪」按钮。
### 连接手机

手机和树莓派接入同一局域网即可。树莓派可通过 Wi-Fi 或网线接入，手机直接用浏览器打开网页。先退出占用 Pico 串口的控制程序，然后在树莓派上运行以下命令。

```bash
cd ~/project
source .venv/bin/activate
pgrep -x pigpiod >/dev/null || sudo pigpiod -l
hostname -I
python 手机控制/server.py --port /dev/ttyACM0
```

在手机上打开 `http://树莓派IP:8000`。例如 `hostname -I` 显示局域网地址为 `192.168.1.42` 时，访问 `http://192.168.1.42:8000`。树莓派重启后重新执行上述命令。

### 驾驶与追踪

拖动圆形摇杆可以前进、后退、左右横移或斜移。长按顺时针或逆时针按钮可原地旋转。松手或失联后小车会停车；网页的「停止」按钮也能结束追踪。

摇杆接近前后或左右轴时会抑制手指的小幅横向偏移。继续斜推会平滑进入斜移。四个斜移方向分别校准，补偿在接近正方向时逐渐归零。实车用相机测量了约 2 秒满杆斜移的车头偏航和路线偏差，行驶时使用固定补偿。满杆的电机占空比上限为 `0.95`。

静态追踪从当前位置开始。动态追踪支持直行后追踪、直行加左移后追踪、直行加右移后追踪。默认直行 1.5 秒、横移 1 秒，可在启动时用 `--forward-seconds` 和 `--strafe-seconds` 修改。这两个时长参数只用于原有的三条路线。选择「移动追踪」可在横移过程中持续追踪固定靶标。退出页面或长时间收不到页面信号时会结束。

手动驾驶正常、点追踪却立即失败时，先检查 `pgrep -ax pigpiod` 是否列出云台服务。若没有输出，运行 `sudo pigpiod -l`，再在手机上重新点追踪。

## 参数与校准

| 项目 | 当前值 | 代码位置 |
| --- | --- | --- |
| 静态追踪双轴 PID | 水平 `(1, 1, 1)`，俯仰 `(2, 2, 2)`，依次为 Kp、Ki、Kd | [静态追踪/laser_aiming.py](静态追踪/laser_aiming.py) |
| 移动追踪双轴 PID | 水平 `(0.003, 0.0006, 0.00022)`，俯仰 `(0.12, 0.04, 0.018)`。水平输出为连续偏航修正量，与静态转向脉冲的单位不同 | [移动追踪/feedback.py](移动追踪/feedback.py) |
| 移动追踪路线与起步 | 单侧 1 米，水平靶距 1.64 米，左右速度估计值均为 0.16 米/秒，起步峰值补偿和预转占空比均为 66% | [移动追踪/demo.py](移动追踪/demo.py) |
| 直行时长、占空比上限、起转补偿 | `1.5 s`、`0.80`、`0.65`，可用 `--seconds`、`--speed`、`--min-duty` 设置 | [动态追踪/laser_aiming.py](动态追踪/laser_aiming.py) |
| 直行三路电机比例 | `FORWARD_WHEEL_SCALE = (0.9, 0.87, 1.0)`，按电机 1、2、3 排列 | [动态追踪/laser_aiming.py](动态追踪/laser_aiming.py) |
| 动态追踪路线读取的横移补偿 | `LEFT_STRAFE_YAW_TRIM = -0.29`、`RIGHT_STRAFE_YAW_TRIM = 0.30` | [基本功能/control.py](基本功能/control.py) |
| 基本功能四向移动校准 | 前进电机比例 `(1.0, 0.80, 1.0)`，后退比例 `(1.0, 0.81, 1.0)`。单独横移的自转补偿为左 `+0.059`、右 `-0.060`，横移小输出按比例增加起转补偿。 | [基本功能/control.py](基本功能/control.py) |
| 手机手动移动校准 | 前进电机比例 `(1.0, 0.80, 1.0)`，后退比例 `(1.0, 0.83, 1.0)`。横移自转补偿为左 `+0.045`、右 `-0.060`。四个斜移方向分别校准，补偿靠近主轴时逐渐归零。 | [手机控制/server.py](手机控制/server.py) |
| 动态追踪起始俯仰 | 默认 `1050 µs`，可用 `--pitch-us` 设置 | [动态追踪/laser_aiming.py](动态追踪/laser_aiming.py) |

直行跑偏时校准三路电机比例。横移产生自转时按方向调整对应的自转补偿。动态模式的横移默认沿用基本功能的占空比和起转补偿，显式传入的 `--speed`、`--min-duty` 同样应用于横移段。

## 实车标定结果

下列数据来自 V3，保留作版本对照。V4 实车视频见[演示视频](#演示视频)。测试使用室内 ArUco ID 0 靶标。主指标是靶心相对图像参考点 `(340, 240)` 的像素误差，水平向右、垂直向下为正。图像参考点比 `640×480` 画面的几何中心向右 20 px。

### 静态追踪重复性

保持靶位和小车位置固定，先用短转向脉冲设置初始水平偏差，再启动原地追踪。左、右起偏各三轮，实际初始水平误差绝对值为 62.5–86.25 px。起始俯仰设为 1050 µs，速度参数为 0.60。

| 起偏方向 | 双轴 ±8 px 持续至少 1 秒 | 达标区间起点（均值 ± 标准差） | 末帧水平 / 垂直平均绝对误差 |
| --- | ---: | ---: | ---: |
| 左 | 3/3 | 5.04 ± 0.08 s | 4.00 / 4.42 px |
| 右 | 3/3 | 4.96 ± 0.06 s | 2.17 / 4.50 px |

六轮共识别 217/217 帧。按水平 ±4 px、垂直 ±8 px 的更严格条件，持续至少 1 秒的有 5/6 轮。时间从首次追踪采样起算，图中的灰色水平虚线标出 ±8 px。[六轮逐帧 CSV](assets/calibration/static-repeatability.csv)

![静态追踪六轮的水平与垂直像素误差收敛曲线](assets/calibration/static-repeatability.png)

### 直行停车后原地对准

代表轮次 R01 设定直行 1.0 s，停车后再原地追踪。停车后首个采样的误差为 `(+159.25, +8.25) px`，**6.52 s** 时两轴首次同时进入 ±8 px，约 **7.12 s** 时程序结束，末帧为 `(+6.00, +4.50) px`。本轮停车后识别 85/85 帧。

<p align="center">
  <a href="assets/calibration/drive-stop-first-frame.jpg"><img src="assets/calibration/drive-stop-first-frame.jpg" width="320" alt="停车后 0.03 秒的相机原帧，靶标在画面右侧"></a>
  <a href="assets/calibration/drive-stop-final-frame.jpg"><img src="assets/calibration/drive-stop-final-frame.jpg" width="320" alt="停车后 7.12 秒的相机原帧，靶标已接近参考点"></a>
</p>

左图为停车后 0.03 s，右图为程序结束前的 7.12 s。点击照片可查看 640×480 相机原帧。

[停车前后的误差收敛曲线](assets/calibration/drive-stop-convergence.png) · [R01 逐帧 CSV](assets/calibration/drive-stop-convergence.csv)

### 移动纸靶的俯仰响应

云台先对准中点，再将靶纸向上移约 5 cm，停留后快速向下回位。用实拍画面的固定背景估计移靶时刻。恢复时间从靶纸到位起算，直到垂直误差进入 ±8 px 并持续至少 1 秒的区间起点。

| 靶标动作 | 开始移动到首条俯仰指令 | 靶纸到位后恢复到 ±8 px |
| --- | ---: | ---: |
| 上移 | 0.13 s | 4.19 s |
| 向下回位 | 0.25 s | 5.00 s |

该轮 20 秒内均识别到靶标（199/199 帧），垂直误差在 ±8 px 内累计 **10.41 s（52.1%）**。两次移靶均迅速触发俯仰指令，随后用了数秒完成纠偏。这些时间对应这一轮人工移靶和初始条件。[响应汇总 CSV](assets/calibration/pitch-step-response.csv) · [逐帧误差与俯仰指令](assets/calibration/pitch-step-frames.csv)

图中的竖向点线表示靶纸到位，竖向虚线表示持续达标区间的起点。

![移靶位移、像素误差和俯仰指令的时间曲线](assets/calibration/pitch-step-response.png)
