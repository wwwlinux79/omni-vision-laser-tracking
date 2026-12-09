"""直行时记录靶标，停车后原地追踪和搜索。"""

from time import monotonic, sleep

FORWARD_DURATION = 1.5
FORWARD_SPEED = 0.80
FORWARD_MIN_DUTY = 0.65
FORWARD_RAMP_SECONDS = 0.30
FORWARD_WHEEL_SCALE = (0.9, 0.87, 1.0)
SEGMENT_PAUSE_SECONDS = 0.20
MIN_DUTY_RAMP_FRACTION = 0.30
YAW_TARGET_OFFSET_PX = 20
ALIGNMENT_TOLERANCE_X = 8
ALIGNMENT_TOLERANCE_Y = 8
ALIGNMENT_HOLD_SECONDS = 0.4
PITCH_MIN_US = 700
PITCH_MAX_US = 1500
PITCH_CENTER_US = 1050
PITCH_STOP_US = None
PITCH_GAIN = 0.12
PITCH_FILTER_WEIGHT = 0.4
MAX_PITCH_STEP = 6
PITCH_UPDATE_SECONDS = 0.20
STATIONARY_TURN_SPEED = 0.50
STATIONARY_TURN_SPEED_STEP = 0.05
STATIONARY_TURN_MAX_SPEED = 0.75
STATIONARY_TURN_MIN_MS = 20
STATIONARY_TURN_MAX_MS = 50
STATIONARY_COARSE_ERROR_PX = 70
STATIONARY_COARSE_MAX_MS = 85
STATIONARY_TURN_BOOST_STEP_MS = 6
STATIONARY_TURN_MAX_BOOST_MS = 18
STATIONARY_TURN_MIN_PROGRESS_PX = 1.0
STATIONARY_TURN_SETTLE_SECONDS = 0.14
SEARCH_AFTER_LOST_FRAMES = 3
SEARCH_EDGE_CONFIRM_FRAMES = 2
SEARCH_EDGE_CONFIRM_SECONDS = 0.25
SEARCH_TURN_MS = 65
SEARCH_TURN_SPEED = 0.62
SEARCH_PITCH_STEP_US = 45
SEARCH_PITCH_SETTLE_SECONDS = 0.45
TREND_RESET_SECONDS = 0.5
TREND_LOOKAHEAD_SECONDS = 0.3
TREND_MAX_EXTRAPOLATION_SECONDS = 1.5
TREND_MAX_OFFSET_PX = 80
FRAME_DELAY = 0.05


class MarkerHistory:
    """Keep the first position and a smoothed velocity for a visible segment."""

    def __init__(self):
        self.first = self.last = None
        self.last_seen = 0.0
        self.velocity = (0.0, 0.0)

    def observe(self, marker, now):
        elapsed = now - self.last_seen
        if self.last is None or elapsed > TREND_RESET_SECONDS:
            self.first = marker
            self.velocity = (0.0, 0.0)
        elif elapsed > 0:
            self.velocity = tuple((velocity + (current - previous) / elapsed) / 2
                                  for current, previous, velocity in zip(marker, self.last, self.velocity))
        self.last = marker
        self.last_seen = now

    def predicted_position(self, now):
        if self.last is None:
            return None
        horizon = min(TREND_MAX_EXTRAPOLATION_SECONDS, now - self.last_seen + TREND_LOOKAHEAD_SECONDS)
        return tuple(position + max(-TREND_MAX_OFFSET_PX, min(TREND_MAX_OFFSET_PX,
                                                             velocity * horizon))
                     for position, velocity in zip(self.last, self.velocity))

    def search_side(self, target_x, now):
        predicted = self.predicted_position(now)
        if predicted is None:
            return 1
        error = predicted[0] - target_x
        if abs(error) > ALIGNMENT_TOLERANCE_X:
            return 1 if error > 0 else -1
        drift = self.last[0] - self.first[0]
        if abs(drift) > ALIGNMENT_TOLERANCE_X:
            return 1 if drift > 0 else -1
        return 1 if self.last[0] >= target_x else -1


def run_laser_aiming(args, board, set_pitch):
    """Drive straight while observing, then turn in place to find and align the marker."""
    from control import MOTION_TIMEOUT_MS, set_motion, step, stop_motion
    from laser_control import laser_switch
    from vision_tracking import HEIGHT, WIDTH, Detector, capture_frame, open_camera

    detector = Detector(args.marker_id)
    history = MarkerHistory()
    target_x = WIDTH / 2 + YAW_TARGET_OFFSET_PX
    target_y = HEIGHT / 2
    pitch = args.pitch_us if args.pitch_us is not None else PITCH_CENTER_US
    stationary_attempt = None
    filtered_pitch_error = None
    aligned_since = None
    search_direction = 0
    search_direction_locked = False
    pitch_search_direction = 0
    pending_edge = None
    edge_frames = 0
    edge_deadline = None
    configured_search_direction = {"left": -1, "right": 1}.get(args.search_direction, 0)
    lost_count = 0

    with laser_switch() as light, open_camera() as camera:
        def observe(*, contrast_retry=False):
            frame = capture_frame(camera)
            marker = detector.marker_position(frame, contrast_retry=contrast_retry)
            if marker is not None:
                history.observe(marker, monotonic())
            return marker, frame

        def drive_segment(axes, seconds, speed, min_duty, *, wheel_scale=(1, 1, 1), ramp_seconds=0):
            ramp_time = min(ramp_seconds, seconds / 2)
            started = monotonic()
            ends = started + seconds
            while (now := monotonic()) < ends:
                remaining = ends - now
                if ramp_time:
                    # Give both drive wheels the configured starting power, then blend into cruise.
                    startup = max(0.0, 1.0 - (now - started) / ramp_time)
                    level = min(1.0, remaining / ramp_time)
                else:
                    startup = 0.0
                    level = 1.0
                scaled_axes = tuple(axis * level for axis in axes)
                scaled_wheels = tuple(1 + (scale - 1) * level * (1 - startup / 2) for scale in wheel_scale)
                applied_min_duty = min_duty + (speed - min_duty) * startup
                timeout_ms = max(1, min(MOTION_TIMEOUT_MS, int(remaining * 1000)))
                set_motion(board, scaled_axes, speed=speed, min_duty=applied_min_duty,
                           wheel_scale=scaled_wheels, timeout_ms=timeout_ms,
                           min_duty_ramp=MIN_DUTY_RAMP_FRACTION if ramp_time else 0)
                observe()
                sleep(min(FRAME_DELAY, max(0.0, ends - monotonic())))
            stop_motion(board)

        set_pitch(pitch)
        capture_frame(camera)
        strafe_name = "左横移" if args.strafe_direction == "left" else "右横移"
        next_action = "原地追踪"
        if args.strafe_seconds is not None:
            next_action = f"{strafe_name} {args.strafe_seconds:g} 秒后原地追踪"
        print(f"激光关闭，3 秒后直行 {args.seconds:g} 秒，随后{next_action}", flush=True)
        sleep(3)
        observe(contrast_retry=True)
        try:
            drive_segment((0, 1, 0), args.seconds, args.speed, args.min_duty,
                          wheel_scale=FORWARD_WHEEL_SCALE, ramp_seconds=FORWARD_RAMP_SECONDS)
            if args.strafe_seconds is not None:
                print(f"直行完成，停车后{strafe_name}", flush=True)
                sleep(SEGMENT_PAUSE_SECONDS)
                observe(contrast_retry=True)
                strafe_axes, strafe_speed, strafe_min_duty = args.strafe_motion
                drive_segment(strafe_axes, args.strafe_seconds, strafe_speed, strafe_min_duty)
                print(f"{strafe_name}完成，开始原地追踪", flush=True)
            else:
                print("直行完成，开始原地追踪", flush=True)
            light.on()
            turn_after = monotonic() + STATIONARY_TURN_SETTLE_SECONDS
            last_pitch_update = monotonic() - PITCH_UPDATE_SECONDS
            last_report = monotonic()

            while True:
                marker, frame = observe(contrast_retry=True)
                now = monotonic()
                if marker is None:
                    aligned_since = None
                    stationary_attempt = None
                    filtered_pitch_error = None
                    lost_count += 1
                    if lost_count >= SEARCH_AFTER_LOST_FRAMES and now >= turn_after:
                        edge = detector.clipped_edge(frame)
                        edge_frames = edge_frames + 1 if edge == pending_edge else 1
                        pending_edge = edge
                        if edge is not None and edge_frames < SEARCH_EDGE_CONFIRM_FRAMES:
                            if edge_deadline is None:
                                edge_deadline = now + SEARCH_EDGE_CONFIRM_SECONDS
                            if now < edge_deadline:
                                sleep(FRAME_DELAY)
                                continue
                            edge = None
                        edge_deadline = None
                        edge_frames = 0
                        if edge in ("top", "bottom"):
                            direction = -1 if edge == "top" else 1
                            if not pitch_search_direction:
                                pitch_search_direction = direction
                            if direction == pitch_search_direction:
                                new_pitch = max(PITCH_MIN_US, min(PITCH_MAX_US, pitch + direction * SEARCH_PITCH_STEP_US))
                                if new_pitch != pitch:
                                    set_pitch(new_pitch)
                                    pitch = new_pitch
                                    last_pitch_update = monotonic()
                                    turn_after = last_pitch_update + SEARCH_PITCH_SETTLE_SECONDS
                                    edge_name = "上沿" if direction < 0 else "下沿"
                                    print(f"[搜索] 疑似标记从画面{edge_name}裁切，调整俯仰至 {pitch} µs", flush=True)
                            sleep(FRAME_DELAY)
                            continue

                        edge_direction = {"left": -1, "right": 1}.get(edge, 0)
                        if not search_direction or (edge_direction and not search_direction_locked):
                            search_direction = configured_search_direction or edge_direction or history.search_side(target_x, now)
                            search_direction_locked = bool(configured_search_direction or edge_direction)
                            prediction = history.predicted_position(now)
                            side = "右" if search_direction > 0 else "左"
                            if configured_search_direction:
                                print(f"按指定方向持续向{side}搜索", flush=True)
                            elif edge_direction:
                                print(f"疑似标记从画面{side}侧裁切，持续向{side}搜索", flush=True)
                            elif prediction is None:
                                print(f"尚未识别到标记，持续向{side}搜索", flush=True)
                            else:
                                print(f"标记丢失，初始 x={history.first[0]:.1f}，最后 x={history.last[0]:.1f}，"
                                      f"预计 x={prediction[0]:.1f}，持续向{side}搜索", flush=True)
                        step(board, (0, 0, search_direction), SEARCH_TURN_MS, speed=min(args.speed, SEARCH_TURN_SPEED))
                        turn_after = monotonic() + STATIONARY_TURN_SETTLE_SECONDS
                else:
                    if search_direction or pitch_search_direction:
                        print("已重新找到标记，恢复对准", flush=True)
                    lost_count = 0
                    search_direction = 0
                    search_direction_locked = False
                    pitch_search_direction = 0
                    pending_edge = None
                    edge_frames = 0
                    edge_deadline = None
                    error_x = marker[0] - target_x
                    error_y = marker[1] - target_y
                    if filtered_pitch_error is None:
                        filtered_pitch_error = error_y
                    else:
                        filtered_pitch_error += PITCH_FILTER_WEIGHT * (error_y - filtered_pitch_error)
                    if (abs(error_y) > ALIGNMENT_TOLERANCE_Y and error_y * filtered_pitch_error > 0
                            and now >= turn_after and now - last_pitch_update >= PITCH_UPDATE_SECONDS):
                        delta = max(-MAX_PITCH_STEP, min(MAX_PITCH_STEP, round(filtered_pitch_error * PITCH_GAIN)))
                        new_pitch = max(PITCH_MIN_US, min(PITCH_MAX_US, pitch + delta))
                        if new_pitch != pitch:
                            set_pitch(new_pitch)
                            pitch = new_pitch
                            last_pitch_update = monotonic()
                    if PITCH_STOP_US is not None and pitch <= PITCH_STOP_US:
                        print(f"俯仰达到近距离停车阈值 {pitch} µs", flush=True)
                        break

                    if abs(error_x) > ALIGNMENT_TOLERANCE_X and now >= turn_after:
                        direction = 1 if error_x > 0 else -1
                        coarse = abs(error_x) > STATIONARY_COARSE_ERROR_PX
                        turn_speed = SEARCH_TURN_SPEED if coarse else STATIONARY_TURN_SPEED
                        max_turn_ms = STATIONARY_COARSE_MAX_MS if coarse else STATIONARY_TURN_MAX_MS
                        stalled_turns = 0
                        if stationary_attempt is not None:
                            previous_x, previous_direction, previous_stalls = stationary_attempt
                            progress = (previous_x - marker[0]) * previous_direction
                            if direction == previous_direction:
                                if progress < STATIONARY_TURN_MIN_PROGRESS_PX:
                                    stalled_turns = previous_stalls + 1
                                else:
                                    stalled_turns = max(0, previous_stalls - 1)
                        requested_speed = turn_speed + stalled_turns * STATIONARY_TURN_SPEED_STEP
                        turn_speed = min(args.speed, STATIONARY_TURN_MAX_SPEED, requested_speed)
                        unused_steps = round(max(0, requested_speed - turn_speed) / STATIONARY_TURN_SPEED_STEP)
                        boost_ms = min(STATIONARY_TURN_MAX_BOOST_MS, unused_steps * STATIONARY_TURN_BOOST_STEP_MS)
                        stationary_attempt = (marker[0], direction, stalled_turns)
                        duration_ms = min(max_turn_ms, STATIONARY_TURN_MIN_MS + round(abs(error_x) * 0.30) + boost_ms)
                        step(board, (0, 0, direction), duration_ms, speed=turn_speed)
                        turn_after = monotonic() + STATIONARY_TURN_SETTLE_SECONDS
                    elif abs(error_x) <= ALIGNMENT_TOLERANCE_X:
                        stationary_attempt = None

                    aligned = (abs(error_x) <= ALIGNMENT_TOLERANCE_X and abs(error_y) <= ALIGNMENT_TOLERANCE_Y
                               and now >= turn_after and now - last_pitch_update >= PITCH_UPDATE_SECONDS)
                    if aligned:
                        if aligned_since is None:
                            aligned_since = now
                        elif now - aligned_since >= ALIGNMENT_HOLD_SECONDS:
                            stop_motion(board)
                            break
                    else:
                        aligned_since = None

                    if now - last_report >= 1.0:
                        print(f"[原地] 标记=({marker[0]:.1f}, {marker[1]:.1f}) "
                              f"误差=({error_x:+.1f}, {error_y:+.1f}) px", flush=True)
                        last_report = now
                sleep(FRAME_DELAY)
        finally:
            stop_motion(board)


def print_aiming_params():
    print(f"动态追踪：先直行 {FORWARD_DURATION:g} 秒并记录标记位置，停车后原地追踪和搜索")
    print(f"标记目标在画面中心右侧 {YAW_TARGET_OFFSET_PX} px，前进速度 {FORWARD_SPEED:g}，"
          f"起转补偿 {FORWARD_MIN_DUTY:g}")
