"""激光常亮自动瞄准系统 - 将 ArUco 标记对准画面中心（不识别光点）"""

from time import sleep

# 控制参数
YAW_TARGET_OFFSET_PX = 20 # 目标点相对画面中心向右约2cm（先按近似像素值试运行）
YAW_THRESHOLD = 6
YAW_STOP_THRESHOLD = 3
PITCH_THRESHOLD = 5
YAW_PULSE_OFFSET_PX = 4
YAW_FINE_MIN_MS = 25
YAW_MAX_DURATION_MS = 140
YAW_SPEED_FACTOR = 0.95

# 水平和俯仰 PID，顺序为 Kp、Ki、Kd
YAW_KP, YAW_KI, YAW_KD = (1.0, 1.0, 1.0)
PITCH_GAIN, PITCH_KI, PITCH_KD = (2, 2, 2)
MAX_PITCH_STEP = 8       # 单次俯仰最大调整量（微秒）
PITCH_MIN_US = 700       # 允许云台抬得更高（原1000）
PITCH_MAX_US = 1500
PITCH_CENTER_US = 1300
PITCH_UP_SIGN = -1


class YawPID:
    """带最小起动脉冲的水平 PID。输入像素，输出毫秒，方向由滞环决定。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.last = None
        self.integral = self.rate = 0.0

    def duration(self, error, now):
        if self.last is not None:
            old, then = self.last
            dt = now - then
            if not 0.01 <= dt <= 0.8 or old * error <= 0:
                self.reset()
            else:
                self.rate += dt / (0.22 + dt) * ((error - old) / dt - self.rate)
                if abs(error) <= 40 and abs(error) >= abs(old) - 1:
                    self.integral = max(-6, min(6, self.integral + YAW_KI * error * dt))
                else:
                    self.integral *= 0.5
        self.last = error, now
        d = max(-16, min(16, YAW_KD * self.rate))
        output = YAW_KP * error + self.integral + d
        # 不允许微分项驱动反向转动，反向必须由新一帧的误差确认。
        along = output if error > 0 else -output
        duration = YAW_FINE_MIN_MS + round(max(0, along - YAW_KP * YAW_PULSE_OFFSET_PX))
        if duration >= YAW_MAX_DURATION_MS:
            self.integral = 0.0
        return min(duration, YAW_MAX_DURATION_MS)


class PitchPID:
    """俯仰增量控制。误差用像素，时间用秒，输出为脉宽增量。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.last = None
        self.integral = self.rate = 0.0

    def update(self, error, now, pitch):
        if abs(error) <= PITCH_THRESHOLD:
            self.reset()
            return 0
        if self.last is not None:
            old, then = self.last
            dt = now - then
            if not 0.01 <= dt <= 0.8 or error * old <= 0:
                self.reset()
            else:
                # 低通微分，限制噪声对单步指令的影响。
                self.rate += dt / (0.22 + dt) * ((error - old) / dt - self.rate)
                # 只在接近中心且误差没有明显减小时累积。
                if abs(error) <= 35 and abs(error) >= abs(old) - 1:
                    self.integral = max(-1.0, min(1.0, self.integral + PITCH_KI * error * dt))
                else:
                    self.integral *= 0.5
        self.last = error, now
        d = max(-2.0, min(2.0, PITCH_KD * self.rate))
        step = round(PITCH_GAIN * error + self.integral + d)
        # 微分只用来减速，不能单独导致反转。
        step = max(0, step) if error > 0 else min(0, step)
        delta = -PITCH_UP_SIGN * step
        if abs(delta) >= MAX_PITCH_STEP or not PITCH_MIN_US < pitch + delta < PITCH_MAX_US:
            self.integral = 0.0
        return max(-MAX_PITCH_STEP, min(MAX_PITCH_STEP, delta))


def run_laser_aiming(args, board, set_pitch):
    """
    激光常亮瞄准主循环

    Args:
        args: 命令行参数
        board: Pico控制板连接
        set_pitch: 俯仰舵机控制函数
    """
    from vision_tracking import HEIGHT, WIDTH, Detector, capture_frame, open_camera
    from laser_control import laser_switch

    from parallel_static import track

    print_aiming_params()
    detector = Detector(args.marker_id)
    center = (WIDTH / 2, HEIGHT / 2)
    pitch = args.pitch_us if args.pitch_us is not None else PITCH_CENTER_US

    print(f"激光瞄准系统启动（云台俯仰 + 底盘水平旋转），起始俯仰={pitch} µs", flush=True)
    print(f"识别标记ID={args.marker_id}，调整参数: 水平启动={YAW_THRESHOLD}px 停止={YAW_STOP_THRESHOLD}px 垂直阈值={PITCH_THRESHOLD}px", flush=True)

    with open_camera() as camera:
        # 预热摄像头
        capture_frame(camera)

        # 云台移动到起始位置
        set_pitch(pitch)
        sleep(0.5)

        print("3秒后开始瞄准...", flush=True)
        sleep(3)

        with laser_switch() as trigger:
            trigger.on()
            print("激光已开启（常亮模式，仅识别标记）", flush=True)
            sleep(0.3)  # 等待激光稳定

            return track(board, set_pitch, pitch, args.speed, center,
                         lambda: detector.marker_position(capture_frame(camera)))


def print_aiming_params():
    print(f"静态并发 PID 水平={(YAW_KP, YAW_KI, YAW_KD)} "
          f"俯仰={(PITCH_GAIN, PITCH_KI, PITCH_KD)}", flush=True)
    print(f"水平启动={YAW_THRESHOLD}px 停止={YAW_STOP_THRESHOLD}px "
          f"俯仰死区={PITCH_THRESHOLD}px 最大步长={MAX_PITCH_STEP}µs "
          f"水平脉冲={YAW_FINE_MIN_MS}–{YAW_MAX_DURATION_MS}ms", flush=True)
