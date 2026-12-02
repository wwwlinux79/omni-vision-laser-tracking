"""激光常亮自动瞄准系统 - 将 ArUco 标记对准画面中心（不识别光点）"""

from time import sleep, monotonic

# 控制参数
YAW_TARGET_OFFSET_PX = 20 # 目标点相对画面中心向右约2cm（先按近似像素值试运行）
YAW_THRESHOLD = 12       # 空闲时超过此误差才启动纠偏
YAW_STOP_THRESHOLD = 4   # 启动后继续小步纠偏，进入此范围才停止
PITCH_THRESHOLD = 8      # 垂直误差阈值（像素），超过此值才调整俯仰
YAW_DURATION_MS = 60     # 粗调最短脉冲
YAW_FINE_ZONE_PX = 40    # 按绝对水平误差划分微调区
YAW_FINE_MIN_MS = 25     # 微调试验下限；保持PWM，只减少通电时间
YAW_MAX_DURATION_MS = 140 # 大误差脉冲上限
YAW_DURATION_PER_PIXEL_MS = 0.9 # 超出死区后的比例时长
YAW_SPEED_FACTOR = 0.95  # 保留本轮已能带动底盘的PWM，避免退回只抖不转
PITCH_GAIN = 0.12        # 俯仰调整增益
MAX_PITCH_STEP = 8       # 单次俯仰最大调整量（微秒）
FRAME_DELAY = 0.20       # 帧间延迟（秒）

# 从 control.py 导入的常量（扩展云台范围）
PITCH_MIN_US = 700       # 允许云台抬得更高（原1000）
PITCH_MAX_US = 1500
PITCH_CENTER_US = 1300
PITCH_UP_SIGN = -1


def aim_step(board, set_pitch, marker, spot, center, pitch, speed, yaw_state=None):
    """
    执行一步瞄准调整（云台俯仰 + 底盘水平旋转）

    重要：激光和摄像头固定在云台上一起转动
    目标：调整云台俯仰和底盘旋转让标记移动到画面中心

    Args:
        board: Pico控制板连接（用于底盘旋转）
        set_pitch: 俯仰舵机控制函数
        marker: 标记中心位置 (x, y)
        spot: 激光光点位置 (x, y)
        center: 图像中心 (x, y)
        pitch: 当前俯仰脉宽
        speed: 底盘旋转速度

    Returns:
        新的俯仰脉宽值
    """
    # 需要标记位置
    if marker is None:
        if yaw_state is not None:
            yaw_state["direction"] = 0
        return pitch

    # 水平目标设在画面中心右侧；垂直目标仍是画面中心
    target_x = center[0] + YAW_TARGET_OFFSET_PX
    target_y = center[1]

    error_x = marker[0] - target_x
    error_y = marker[1] - target_y

    # 调试输出
    print(f"[调试] 水平目标x={target_x:.1f}（中心右偏{YAW_TARGET_OFFSET_PX}px），中心=({center[0]:.1f},{center[1]:.1f}) 标记=({marker[0]:.1f},{marker[1]:.1f}) 误差=({error_x:.1f},{error_y:.1f})", flush=True)

    # 水平调整：采用较短的比例脉冲，减轻固定长脉冲引起的越中心反转
    direction = 1 if error_x > 0 else -1
    active = yaw_state is not None and yaw_state.get("direction", 0) != 0
    if active and (abs(error_x) <= YAW_STOP_THRESHOLD or
                   direction != yaw_state["direction"]):
        # 到达中心或跨过中心后结束这一轮；反向需再次超过启动阈值。
        yaw_state["direction"] = 0
        active = False
    should_turn = active or abs(error_x) > YAW_THRESHOLD
    if board is not None and should_turn:
        if yaw_state is not None:
            yaw_state["direction"] = direction
        overshoot = max(0, abs(error_x) - YAW_THRESHOLD)
        yaw = (speed * YAW_SPEED_FACTOR) if error_x > 0 else -(speed * YAW_SPEED_FACTOR)
        if abs(error_x) <= YAW_FINE_ZONE_PX:
            # 在死区边缘从25ms起，连续过渡到40px处的60ms。
            fraction = overshoot / (YAW_FINE_ZONE_PX - YAW_THRESHOLD)
            duration_ms = round(YAW_FINE_MIN_MS +
                                fraction * (YAW_DURATION_MS - YAW_FINE_MIN_MS))
        else:
            duration_ms = max(
                YAW_DURATION_MS,
                min(YAW_MAX_DURATION_MS, round(overshoot * YAW_DURATION_PER_PIXEL_MS)),
            )
        from control import step
        step(board, (0, 0, yaw), duration_ms)
        print(f"[水平] 误差={error_x:.1f}px, yaw={yaw:.2f}, 持续{duration_ms}ms", flush=True)

    # 垂直调整：调整俯仰舵机
    new_pitch = pitch
    if abs(error_y) > PITCH_THRESHOLD:
        # error_y > 0: 标记在中心下方，需要向下调整云台（让标记向上移动到中心）
        # error_y < 0: 标记在中心上方，需要向上调整云台（让标记向下移动到中心）
        delta = max(-MAX_PITCH_STEP, min(MAX_PITCH_STEP,
                    round(-PITCH_UP_SIGN * error_y * PITCH_GAIN)))
        new_pitch = max(PITCH_MIN_US, min(PITCH_MAX_US, pitch + delta))
        print(f"[俯仰] 误差={error_y:.1f}px, delta={delta}, 新脉宽={new_pitch}", flush=True)

    if new_pitch != pitch:
        set_pitch(new_pitch)
        print(f"[执行] 俯仰调整: {pitch} → {new_pitch}", flush=True)

    return new_pitch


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

            consecutive_detections = 0
            last_report_time = monotonic()
            marker_lost_count = 0  # 标记丢失计数
            yaw_state = {"direction": 0}

            print("开始实时瞄准，按 Ctrl+C 停止", flush=True)

            try:
                while True:
                    frame = capture_frame(camera)
                    marker = detector.marker_position(frame)

                    # 不用历史标记驱动电机；丢失后需重新连续检测两次。
                    if marker is None:
                        marker_lost_count += 1
                        if marker_lost_count == 1:
                            print("[警告] 标记丢失，暂停调整", flush=True)
                    else:
                        if marker_lost_count > 0:
                            print(f"[恢复] 重新检测到标记 y={marker[1]:.1f}", flush=True)
                        marker_lost_count = 0

                    # 仅报告标记相对于画面中心的误差。
                    now = monotonic()
                    if now - last_report_time >= 1.0:
                        marker_px = tuple(round(v, 1) for v in marker) if marker else None
                        offset = None if marker is None else (
                            round(marker[0] - center[0], 1), round(marker[1] - center[1], 1))
                        print(f"标记={marker_px} 标记-画面中心={offset} 水平目标右偏={YAW_TARGET_OFFSET_PX}px 俯仰={pitch}µs", flush=True)
                        last_report_time = now

                    # 执行瞄准调整（只需要标记，不需要光点）
                    if marker is not None:
                        consecutive_detections += 1
                        # 连续检测到2帧后才开始调整，提高稳定性
                        if consecutive_detections >= 2:
                            pitch = aim_step(board, set_pitch, marker, None, center,
                                           pitch, args.speed, yaw_state)
                    else:
                        consecutive_detections = 0
                        yaw_state["direction"] = 0

                    # 控制帧率
                    sleep(FRAME_DELAY)

            except KeyboardInterrupt:
                print("\n瞄准已停止", flush=True)
            finally:
                # 激光会在 laser_switch 上下文退出时自动关闭
                print("激光已关闭", flush=True)


def print_aiming_params():
    """打印当前瞄准参数配置"""
    print("=" * 50)
    print("激光瞄准参数配置:")
    print(f"  水平误差阈值: {YAW_THRESHOLD} 像素")
    print(f"  垂直误差阈值: {PITCH_THRESHOLD} 像素")
    print(f"  俯仰调整增益: {PITCH_GAIN}")
    print(f"  最大俯仰步长: {MAX_PITCH_STEP} 微秒")
    print(f"  水平旋转时长: {YAW_DURATION_MS}-{YAW_MAX_DURATION_MS} 毫秒")
    print(f"  帧处理延迟: {FRAME_DELAY} 秒")
    print("=" * 50)
