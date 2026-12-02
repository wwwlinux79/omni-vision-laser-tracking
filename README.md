# 基于三轮全向底盘与单轴云台的移动视觉激光追踪系统

<p align="center">
  <strong>基于 Raspberry Pi + RP2040 + CSI 摄像头 + ArUco 的视觉追踪小车</strong>
</p>

<p align="center">
  <a href="#功能概览">功能概览</a> ·
  <a href="#快速开始">快速开始</a> ·
  <a href="#演示视频">演示视频</a> ·
  <a href="#项目结构">项目结构</a> ·
  <a href="#参数与校准">参数与校准</a>
</p>

> 项目包含基本功能测试、停车静态追踪、先直行后追踪的动态模式，以及移动靶追踪演示。

## 整车外观

<p align="center">
  <img src="assets/outlook/outlook1.jpg" width="420" alt="三轮全向底盘视觉追踪小车整车外观图一">
  &nbsp;&nbsp;
  <img src="assets/outlook/outlook2.jpg" width="420" alt="三轮全向底盘视觉追踪小车整车外观图二">
</p>

<p align="center"><em>Raspberry Pi、三轮全向底盘、CSI 摄像头与单轴俯仰云台组成的整车</em></p>

## 追踪使用的 ArUco 标记

<p align="center">
  <img src="assets/marker.png" width="240" alt="视觉追踪使用的 ArUco 标记">
</p>

<p align="center"><em>将此标记打印或显示在目标上；启动时通过 <code>--marker-id</code> 指定对应编号（默认 ID：0，字典：DICT_4X4_50）。</em></p>

## 功能概览

| 模式 | 工作方式 | 适用场景 |
| --- | --- | --- |
| **基本功能** | 单独测试三轮全向底盘、俯仰舵机、摄像头和激光模块 | 接线、方向和硬件调试 |
| **静态追踪** | 底盘停车，通过水平旋转和俯仰云台将 ArUco 标记保持在画面目标位置 | 固定目标、精确瞄准 |
| **动态追踪** | 先直行 3 秒，随后停车并切换到静态视觉追踪 | 接近目标后自动瞄准 |
| **移动靶追踪** | 摄像头持续识别移动中的 ArUco 标记，并实时调整方向 | 移动目标演示 |

核心流程：

```text
CSI 摄像头采集画面
        ↓
OpenCV ArUco 识别 DICT_4X4_50 标记
        ↓
计算标记中心与画面目标点的误差
        ├── 水平误差 → 三轮全向底盘自转
        └── 垂直误差 → 单轴俯仰舵机
        ↓
激光模块由 Raspberry Pi GPIO 控制
```

## 演示视频

以下视频均已更新为当前版本的演示素材。

### 动态追踪

| 演示 1 | 演示 2 |
| --- | --- |
| [▶ 动态追踪 1](assets/demo/动态追踪/动态追踪1.mp4) | [▶ 动态追踪 2](assets/demo/动态追踪/动态追踪2.mp4) |

动态模式行为：小车先以设定速度直行 3 秒，随后停车、开启激光并进入静态视觉追踪；目标短暂离开视野时会进行低幅度左右扫描，完成一轮左右搜索仍未发现目标时会逐步抬头扩大搜索范围。

### 静态追踪

| 演示 1 | 演示 2 | 演示 3 | 演示 4 |
| --- | --- | --- | --- |
| [▶ 静态追踪 1](assets/demo/静态追踪/静态追踪1.mp4) | [▶ 静态追踪 2](assets/demo/静态追踪/静态追踪2.mp4) | [▶ 静态追踪 3](assets/demo/静态追踪/静态追踪3.mp4) | [▶ 静态追踪 4](assets/demo/静态追踪/静态追踪4.mp4) |

### 移动靶追踪

[▶ 播放移动靶追踪视频](assets/demo/移动靶追踪/移动靶追踪.mp4)

### 基本功能

- [▶ 三轮全向底盘演示](assets/demo/基本功能/基本功能地盘demo.mp4)
- [▶ 舵机演示](assets/demo/基本功能/舵机demo.mp4)

> GitHub 网页端可以直接点击以上链接播放或下载 MP4 文件。

## 硬件组成

- Raspberry Pi：运行 Python、Picamera2、OpenCV 和控制逻辑
- RP2040 / Raspberry Pi Pico：输出三路电机 PWM，执行底盘动作
- 三轮全向底盘：通过 120° 轮组混控实现前进、横移和自转
- CSI 摄像头：当前测试分辨率为 `640×480`
- 单轴舵机云台：同时安装摄像头和激光模块
- 激光模块：由 Raspberry Pi GPIO 控制
- ArUco 标记：使用 `DICT_4X4_50`，默认追踪 ID 为 `0`

接线图和物料图：

| 接线图 | 物料图 |
| --- | --- |
| ![接线图](assets/hardware/wiring-diagram.png) | ![物料图](assets/hardware/bill-of-materials.png) |

## 环境准备

建议在 Raspberry Pi 上使用 Python 虚拟环境：

```bash
cd /home/pi4/project
python3 -m venv .venv
source .venv/bin/activate
pip install opencv-contrib-python numpy picamera2 pyserial mpremote pigpio
sudo systemctl enable --now pigpiod
```

运行前确认：

1. CSI 摄像头已连接并可被 `libcamera` 识别。
2. RP2040 已通过 USB 连接，通常设备为 `/dev/ttyACM0`。
3. `pigpiod` 服务正在运行。
4. 激光模块已固定并确认不会照射人眼或反光表面。
5. ArUco 标记尺寸足够大、清晰，并且 `--marker-id` 与实际标记编号一致。

## 快速开始

### 1. 基本功能与底盘测试

进入基本功能目录：

```bash
cd /home/pi4/project/基本功能
```

常用示例：

```bash
# 查看帮助
python control.py --help

# 前进测试
python control.py forward --port /dev/ttyACM0 --seconds 1

# 底盘动作序列测试
python control.py motion-test --port /dev/ttyACM0

# 手动测试俯仰舵机
python control.py tilt --pitch-us 1000

# 观察摄像头和 ArUco 识别结果
python control.py observe --marker-id 0
```

### 2. 静态追踪

```bash
cd /home/pi4/project
bash 静态追踪/start_laser_aim.sh --marker-id 0 --pitch-us 1050
```

需要明确指定串口时：

```bash
python 静态追踪/control.py laser-aim \
  --port /dev/ttyACM0 \
  --marker-id 0 \
  --pitch-us 1050 \
  --speed 0.6
```

静态追踪会停车识别目标；检测到目标后，底盘负责水平旋转，舵机负责俯仰调整。按 `Ctrl+C` 安全退出。

### 3. 动态追踪

```bash
cd /home/pi4/project/动态追踪
./start_laser_aim.sh --marker-id 0
```

当前动态模式流程：

1. 相机开启，激光关闭。
2. 小车直行 3 秒。
3. 底盘停车，开启激光。
4. 直接进入静态追踪逻辑。
5. 连续丢失目标后进行快速、低幅度的左右扫描。
6. 完成一轮左右扫描仍找不到目标时，俯仰云台向上调整一小步，再继续扫描。
7. 重新检测到目标后立即停止搜索，恢复水平和俯仰闭环追踪。

可调启动参数：

```bash
./start_laser_aim.sh \
  --marker-id 0 \
  --speed 0.80 \
  --min-duty 0.65 \
  --pitch-us 1050
```

## 参数与校准

### 视觉参数

| 参数 | 默认值 | 说明 |
| --- | ---: | --- |
| `--marker-id` | `0` | `DICT_4X4_50` 标记编号，范围 `0–49` |
| `--pitch-us` | `1050`（动态脚本） | 启动时的俯仰舵机脉宽 |
| 摄像头画面 | `640×480` | 当前视觉处理分辨率 |

### 动态模式参数

参数位于 `动态追踪/laser_aiming.py`：

| 参数 | 当前值 | 作用 |
| --- | ---: | --- |
| `FORWARD_DURATION` | `3.0` | 初始直行时长，单位秒 |
| `FORWARD_SPEED` | `0.80` | 直行速度上限 |
| `FORWARD_MIN_DUTY` | `0.65` | 电机克服静止死区的起转补偿 |
| `FORWARD_WHEEL_SCALE` | `(0.9, 0.87, 1.0)` | 三路电机直行比例校准 |
| `SEARCH_AFTER_LOST_FRAMES` | `3` | 连续丢失多少帧后开始搜索 |
| `SEARCH_PULSES_PER_SWEEP` | `8` | 每个方向的搜索脉冲数量 |
| `SEARCH_PULSE_MS` | `55` | 单个搜索脉冲时长 |
| `SEARCH_PITCH_STEP` | `20` | 完整左右扫描后抬头的脉宽步长 |

`FORWARD_WHEEL_SCALE = (a, b, c)` 按电机通道 1、2、3 的顺序设置输出比例，只用于初始直行阶段。例如 `(1.0, 1.1, 1.0)` 表示第二路电机相对增强，实际值应通过地面直行测试逐步校准。

### 安全停止

所有持续运行模式都支持：

```text
Ctrl+C
```

程序退出时会停止底盘、关闭激光，并释放摄像头、舵机和串口资源。首次测试应抬高车轮或预留足够空间，确认电机方向和急停流程后再落地运行。

## 项目结构

```text
.
├── README.md
├── QUICKREF.txt
├── 基本功能/
│   ├── control.py          # 基本动作、底盘、舵机、摄像头和激光入口
│   ├── pico_control.py     # RP2040 三轮电机控制
│   ├── vision_tracking.py  # ArUco 与摄像头读取
│   └── laser_control.py    # 激光 GPIO 控制
├── 静态追踪/
│   ├── control.py
│   ├── laser_aiming.py     # 静态水平/俯仰追踪算法
│   ├── vision_tracking.py
│   └── start_laser_aim.sh
├── 动态追踪/
│   ├── control.py
│   ├── laser_aiming.py     # 直行、停车、静态追踪与丢失搜索
│   ├── vision_tracking.py
│   └── start_laser_aim.sh
└── assets/
    ├── demo/               # 基本、静态、动态和移动靶视频
    ├── hardware/           # 接线图、物料图
    └── outlook/            # 整机照片
```

## 目录

- [静态追踪说明](静态追踪/README.md)
- [动态追踪入口](动态追踪/start_laser_aim.sh)
- [基本功能入口](基本功能/)
- [演示视频](#演示视频)

## 许可证

本项目用于个人机器人、视觉控制和嵌入式实验。使用激光模块时请遵守当地法规和安全规范，严禁对准人眼、车辆、航空器或其他可能造成伤害的目标。
