"""One lateral round trip. Only the phone controller launches this demo."""
import argparse
from feedback import Feedback, MAX_AGE, PID, YAW_PID, replace
import sys
from math import atan2, sin, cos
from pathlib import Path
from time import monotonic, sleep

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "动态追踪"))
import control as chassis
from laser_control import laser_switch
from vision_tracking import Detector, open_camera, capture_frame
from laser_aiming import (PITCH_MIN_US, PITCH_MAX_US, PITCH_CENTER_US,
                          YAW_TARGET_OFFSET_PX, MAX_PITCH_STEP)

# 单程距离及地面实测速度（初值待标定）。车头起始时正对靶纸。
DISTANCE_M = 1.0
TARGET_DEPTH_M = 1.64
ROUTE = (0.0, DISTANCE_M, -DISTANCE_M, 0.0)
RIGHT_MPS = 0.16
LEFT_MPS = 0.16
WATCHDOG_MS = 220
LOST_TIMEOUT = 1.5
PAUSE_LIMIT = 4.0
RAMP = 0.35
# pwm_test.py 测的是最大通道的占空比，不是每只轮子的下限。
START_PEAK = 0.66
PRETURN_PWM = 0.66
YAW_SLEW = 1.5      # 每秒允许的偏航反馈变化量
WHEEL_ARM_M = 0.07  # 底盘中心至轮接地点的有效力臂，待量测


def motion(start, end, elapsed, duration, correction):
    direction = 1 if end > start else -1
    # 加减速各占 RAMP 秒，梯形速度曲线积分为 duration - RAMP。
    scale = min(1, elapsed / RAMP, (duration - elapsed) / RAMP)
    t = min(elapsed, duration - elapsed)
    area = t*t/(2*RAMP) if t < RAMP else t - RAMP/2
    fraction = area / (duration - RAMP)
    if elapsed > duration/2:
        fraction = 1 - fraction
    x = start + (end - start) * fraction
    bearing = atan2(x, TARGET_DEPTH_M)
    lateral = direction * 0.84 * scale
    right = lateral * cos(bearing)
    forward = -lateral * sin(bearing)
    # 顺时针为正。车头指向靶纸的角度为 -atan(x / depth)。
    # 微分后乘以轮臂，再按横移速度单位归一化，作为三轮共同切向项。
    feedforward = -lateral * WHEEL_ARM_M * TARGET_DEPTH_M / (TARGET_DEPTH_M**2 + x*x)
    trim = abs(right) * (-0.060 if direction > 0 else 0.059)
    yaw = trim + feedforward + correction
    return right, forward, yaw


def drive_pwm(axes, elapsed, correction):
    power = dict(speed=0.95, min_duty=0.5225, min_duty_ramp=0.90)
    pwm = chassis.wheel_duties(*axes, **power)
    peak = max(map(abs, pwm))
    # 仅补偿每段的起步区，不放大零指令、纯转向或明显偏航修正。
    if (0 < elapsed < RAMP and 0 < peak < START_PEAK * 65535
            and abs(axes[0]) > 0.05 and abs(correction) <= 0.25 * abs(axes[0])):
        factor = START_PEAK * 65535 / peak
        return tuple(round(v * factor) for v in pwm), True
    return pwm, False


def run(board, tilt, light, detect):
    pitch = PITCH_CENTER_US
    tilt(pitch)
    print("倒计时 3 秒，确认标记后开光，预对准后横移", flush=True)
    sleep(3)
    feedback = Feedback(detect, tilt, pitch, (PITCH_MIN_US, PITCH_MAX_US), MAX_PITCH_STEP)
    yaw = PID(YAW_PID, 0.24, 3)
    previous_epoch = 0
    started = monotonic()
    print("移动追踪：并发双轴 PID · 峰值起步补偿", flush=True)
    locked = 0
    paused_at = None
    missing_since = None
    seen = 0
    next_log = next_turn = next_drive_log = 0.0
    progress = None
    last_send = None
    leg = 0
    elapsed = 0.0
    moving = False
    try:
        feedback.start()
        while leg < len(ROUTE) - 1:
            epoch, before, marker = feedback.read()
            if epoch != previous_epoch:
                previous_epoch = epoch
                marker = None
            now = monotonic()
            stale = now - before >= MAX_AGE
            reason = "取帧超时" if stale else "未识别到标记" if marker is None else ""
            # 连续丢标与整次暂停分别计时。短暂重现不能无限延长暂停。
            if paused_at is not None:
                if missing_since is not None and now - missing_since >= LOST_TIMEOUT:
                    print(f"已停车：连续无有效画面 {LOST_TIMEOUT} 秒", flush=True)
                    return
                if now - paused_at >= PAUSE_LIMIT:
                    print(f"已停车：暂停 {PAUSE_LIMIT} 秒仍未稳定对准", flush=True)
                    return
                if reason and missing_since is None:
                    missing_since = now
            if not reason:
                missing_since = None
            if now - started > 35:
                print("移动追踪超时，已停车", flush=True)
                return
            if reason:
                light.off()
                progress = None
                seen = locked = 0
                yaw.reset()
                if moving or now >= next_log:
                    print(f"[暂停] {reason}，帧耗时 {(now-before)*1000:.0f} ms", flush=True)
                    next_log = now + 0.5
                if moving:
                    chassis.stop_motion(board)
                    paused_at = missing_since = now
                    moving = False
                    # 暂停后只恢复剩余行程，不盲走，也不重跑整段。
                    elapsed = min(duration, elapsed + min(now - previous_drive, WATCHDOG_MS / 1000))
                continue

            dx, dy = marker[0] - (320 + YAW_TARGET_OFFSET_PX), marker[1] - 240
            if abs(dx) > 110 or (moving and abs(dy) > 120):
                print(f"标记偏离过大，停车 dx={dx:.1f} dy={dy:.1f}", flush=True)
                return
            # 仅第一次起步且初始偏差很大时预转；重锁和换向沿用混控。
            preturn = not moving and paused_at is None and abs(dx) > 45
            if not moving and now >= next_log:
                phase = "重锁" if paused_at is not None else "预对准"
                wait = "确认标记" if seen < 2 else "初始预转" if preturn else "等待俯仰" if abs(dy)>25 else "确认起步"
                print(f"[{phase}] {wait} dx={dx:.1f} dy={dy:.1f} 舵机={feedback.pitch}us", flush=True)
                next_log = now + 0.25
            seen += 1
            if seen < 3:
                continue
            if seen == 3:
                light.on()
            if feedback.stop.is_set() or feedback.epoch != epoch:
                continue
            replace(feedback.targets, (epoch, before, dy))
            # 用连续有效帧观察大偏差是否收敛；没有编码器，不能据此断言堵转。
            if preturn or (moving and abs(dx) > 30):
                if (progress is None or dx * progress[0] <= 0
                        or abs(dx) <= abs(progress[0]) - 4):
                    progress = (dx, now)
                elif now - progress[1] >= 1.2:
                    print(f"[停车] 水平误差持续未收敛：{progress[0]:.1f} → {dx:.1f}px，请检查车轮和画面", flush=True)
                    return
            else:
                progress = None
            correction = yaw.update(dx, before)

            start, end = ROUTE[leg:leg + 2]
            direction = 1 if end > start else -1
            duration = abs(end - start) / (RIGHT_MPS if direction > 0 else LEFT_MPS) + RAMP
            if not moving:
                if now < next_turn:
                    continue
                if preturn or abs(dy) > 25:
                    locked = 0
                    if preturn:
                        # 只在画面重新确认后原地小步校正，不盲搜。
                        chassis.step(board, (0, 0, 1 if dx > 0 else -1),
                                     min(65, 25 + round(abs(correction) * 133)), speed=PRETURN_PWM)
                        next_turn = monotonic() + 0.10
                    continue
                locked += 1
                if locked < 3:
                    continue
                previous_drive = now
                applied_yaw = correction if elapsed > 0 else 0.0
                yaw.reset()
                paused_at = None
                last_send = None
                next_drive_log = 0.0
                moving = True
                print(f"移动追踪 第 {leg+1} 段，目标横坐标 {end:+.1f} m", flush=True)
            # 只累计实际发送横移指令的时间，暂停期间不推进路线。
            dt = min(now - previous_drive, WATCHDOG_MS / 1000)
            elapsed += dt
            previous_drive = now
            if elapsed >= duration:
                chassis.stop_motion(board)
                moving = False
                yaw.reset()
                leg += 1
                elapsed = 0.0
                locked = 0
                if leg < len(ROUTE) - 1:
                    paused_at = now
                    print("[换向] 主动停车 150ms，随后重新确认标记", flush=True)
                    sleep(0.15)
                continue
            # 同向修正限制跳变；反向时先撤销旧方向，避免继续推向错误侧。
            if applied_yaw * correction <= 0:
                applied_yaw = 0.0
            limit = YAW_SLEW * min(dt, 0.05)
            applied_yaw += max(-limit, min(limit, correction - applied_yaw))
            axes = motion(start, end, elapsed, duration, applied_yaw)
            pwm, boosted = drive_pwm(axes, elapsed, applied_yaw)
            send = monotonic()
            gap = 0 if last_send is None else (send - last_send) * 1000
            board.exec(f"_basic_robot.set_motion({pwm!r}, {WATCHDOG_MS!r})")
            serial_ms = (monotonic() - send) * 1000
            last_send = send
            if now >= next_drive_log or max(gap, serial_ms) >= WATCHDOG_MS:
                duty = tuple(round(100 * w / 65535, 1) for w in pwm)
                print(f"[横移{leg+1} {elapsed:.2f}s] dx={dx:.1f} dy={dy:.1f} "
                      f"起步补偿={int(boosted)} 修正={applied_yaw:+.3f} 三轮指令%={duty} 偏航={axes[2]:+.3f} 舵机={feedback.pitch}us "
                      f"间隔={gap:.0f}ms 串口={serial_ms:.0f}ms", flush=True)
                next_drive_log = now + (0.10 if elapsed < RAMP else 0.25)
        print("移动追踪：三段均已执行完毕", flush=True)
    finally:
        feedback.stop.set()
        try:
            try:
                light.off()
            finally:
                chassis.stop_motion(board)
        finally:
            feedback.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True)
    parser.add_argument("--marker-id", type=int, default=0)
    args = parser.parse_args()
    detector = Detector(args.marker_id)
    with chassis.connect_robot(args.port) as board:
        chassis.stop_motion(board)
        with chassis.connect_gimbal() as tilt, laser_switch() as light, open_camera() as camera:
            def detect():
                return detector.marker_position(capture_frame(camera), contrast_retry=True)
            run(board, tilt, light, detect)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
