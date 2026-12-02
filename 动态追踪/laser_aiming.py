"""先直行，再切换为静态视觉瞄准。"""

from time import sleep, monotonic

FORWARD_DURATION = 3.0
FORWARD_SPEED = 0.80
FORWARD_MIN_DUTY = 0.65
FORWARD_RIGHT_BIAS = 0.0
# 直行向右偏时，降低右侧对应轮的输出；先用小幅校准。
FORWARD_WHEEL_SCALE = (0.9, 0.87, 1.0)
PITCH_MIN_US = 700
PITCH_MAX_US = 1500
PITCH_CENTER_US = 1050
PITCH_STOP_US = None
SEARCH_AFTER_LOST_FRAMES = 3
SEARCH_PULSES_PER_SWEEP = 8
SEARCH_PULSE_MS = 55
SEARCH_PITCH_STEP = 20
SEARCH_PITCH_MIN_US = 700
SEARCH_YAW = 1
FRAME_DELAY = 0.20


def run_laser_aiming(args, board, set_pitch):
    """相机持续开启：先直行两秒，停车后立即开启激光并静态追踪。"""
    from vision_tracking import HEIGHT, WIDTH, Detector, capture_frame, open_camera
    from laser_control import laser_switch
    import importlib.util
    from pathlib import Path
    static_path = Path(__file__).resolve().parents[1] / "静态追踪" / "laser_aiming.py"
    spec = importlib.util.spec_from_file_location("static_laser_aiming", static_path)
    static_module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(static_module)
    static_aim_step = static_module.aim_step

    detector = Detector(args.marker_id)
    center = (WIDTH / 2, HEIGHT / 2)
    pitch = args.pitch_us if args.pitch_us is not None else PITCH_CENTER_US
    speed = getattr(args, "speed", FORWARD_SPEED)
    min_duty = getattr(args, "min_duty", FORWARD_MIN_DUTY)

    print(f"动态追踪启动：先直行 {FORWARD_DURATION:g} 秒，随后切换静态追踪，起始俯仰={pitch} µs", flush=True)
    set_pitch(pitch)

    with open_camera() as camera:
        capture_frame(camera)
        print("3秒后开始直行（相机保持开启，激光关闭）...", flush=True)
        sleep(3)

        from control import set_motion, stop_motion
        straight_axes = (FORWARD_RIGHT_BIAS, 1.0, 0.0)
        set_motion(board, straight_axes, speed=speed, min_duty=min_duty,
                   wheel_scale=FORWARD_WHEEL_SCALE)
        started = monotonic()
        while monotonic() - started < FORWARD_DURATION:
            # 用固定的小幅右分量抵消底盘左偏；直行阶段不做视觉转向。
            set_motion(board, straight_axes, speed=speed, min_duty=min_duty,
                   wheel_scale=FORWARD_WHEEL_SCALE)
            capture_frame(camera)
            sleep(0.20)
        stop_motion(board)
        print("直行结束，底盘已停车，立即切换静态追踪", flush=True)

        # 激光只在底盘停车后打开，避免直行阶段干扰视觉。
        with laser_switch() as trigger:
            trigger.on()
            sleep(0.10)
            print("激光已开启，进入静态追踪", flush=True)
            yaw_state = {"direction": 0}
            lost_count = 0
            search_sweep = 0
            last_report = monotonic()

            try:
                while True:
                    frame = capture_frame(camera)
                    marker = detector.marker_position(frame)
                    if marker is None:
                        yaw_state["direction"] = 0
                        lost_count += 1
                        if lost_count >= SEARCH_AFTER_LOST_FRAMES:
                            from control import step
                            search_yaw = 1 if (search_sweep // SEARCH_PULSES_PER_SWEEP) % 2 == 0 else -1
                            step(board, (0, 0, search_yaw), SEARCH_PULSE_MS,
                                 speed=speed, min_duty=min_duty)
                            search_sweep += 1
                            if search_sweep % (2 * SEARCH_PULSES_PER_SWEEP) == 0:
                                old_pitch = pitch
                                pitch = max(SEARCH_PITCH_MIN_US, pitch - SEARCH_PITCH_STEP)
                                if pitch != old_pitch:
                                    set_pitch(pitch)
                                    print(f"[静态追踪] 左右搜索一来回未发现目标，抬头至 {pitch} µs", flush=True)
                            print(f"[静态追踪] 目标丢失，快速扫描 yaw={search_yaw:+d}", flush=True)
                        else:
                            stop_motion(board)
                            print("[静态追踪] 未检测到标记，保持停车", flush=True)
                    else:
                        lost_count = 0
                        search_sweep = 0
                        pitch = static_aim_step(
                            board, set_pitch, marker, None, center, pitch,
                            speed, yaw_state)
                        if PITCH_STOP_US is not None and pitch <= PITCH_STOP_US:
                            stop_motion(board)
                            print(f"[停车] 俯仰达到近距离阈值 {pitch} µs", flush=True)
                            break

                    if monotonic() - last_report >= 1.0:
                        print(f"[静态追踪] 当前俯仰={pitch} µs", flush=True)
                        last_report = monotonic()
                    sleep(FRAME_DELAY)
            except KeyboardInterrupt:
                print("\n瞄准已停止", flush=True)
            finally:
                stop_motion(board)
                print("激光已关闭", flush=True)


def print_aiming_params():
    print("动态追踪：直行 2 秒后切换静态追踪")
    print(f"直行速度: {FORWARD_SPEED}, 起转补偿: {FORWARD_MIN_DUTY}")
    print(f"起始俯仰: {PITCH_CENTER_US} µs, 近距离停车阈值: {PITCH_STOP_US} µs")
