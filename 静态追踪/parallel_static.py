"""Static tracking: camera on main thread, one owner per actuator."""
from queue import Empty, Queue
from threading import Event, Thread
from time import monotonic

from laser_aiming import (PitchPID, YawPID, PITCH_THRESHOLD, PITCH_MIN_US,
                          PITCH_MAX_US, YAW_TARGET_OFFSET_PX, YAW_SPEED_FACTOR,
                          YAW_STOP_THRESHOLD, YAW_THRESHOLD)

MAX_AGE = 0.15
YAW_PAUSE = 0.09
PITCH_TICK = 0.02


def track(board, set_pitch, pitch, speed, center, detect):
    from control import step

    stop = Event()
    errors = Queue()
    yaw_box, pitch_box = Queue(1), Queue(1)
    generation = 0
    valid_until = 0.0
    latest_y = 0.0

    def valid(epoch):
        return not stop.is_set() and epoch == generation and monotonic() < valid_until

    def yaw_loop():
        pid = YawPID()
        direction = 0
        previous = None
        ready = 0.0
        while not stop.is_set():
            try:
                epoch, stamp, marker = yaw_box.get(timeout=0.05)
            except Empty:
                continue
            if previous != epoch:
                pid.reset()
                direction = 0
                previous = epoch
            if stamp < ready or monotonic() - stamp > MAX_AGE or not valid(epoch):
                continue
            error = marker[0] - center[0] - YAW_TARGET_OFFSET_PX
            sign = 1 if error > 0 else -1
            if abs(error) <= YAW_STOP_THRESHOLD or (direction and direction != sign):
                direction = 0
                pid.reset()
                continue
            if not direction and abs(error) <= YAW_THRESHOLD:
                continue
            direction = sign
            ms = pid.duration(error, stamp)
            if valid(epoch):
                step(board, (0, 0, sign * speed * YAW_SPEED_FACTOR), ms)
                # Discard observations taken before this pulse finished settling.
                ready = monotonic() + YAW_PAUSE

    def pitch_loop():
        nonlocal pitch
        pid = PitchPID()
        previous = None
        while not stop.is_set():
            try:
                epoch, stamp, marker = pitch_box.get(timeout=0.05)
            except Empty:
                continue
            if epoch != previous:
                pid.reset()
                previous = epoch
            if not valid(epoch) or monotonic() - stamp > MAX_AGE:
                continue
            error = marker[1] - center[1]
            delta = pid.update(error, stamp, pitch)
            start = pitch
            target = max(PITCH_MIN_US, min(PITCH_MAX_US, start + delta))
            if target == start:
                continue
            # Spread one bounded PID increment over four servo periods.
            for i in range(1, 5):
                if not valid(epoch) or monotonic() - stamp > MAX_AGE:
                    break
                if abs(latest_y) <= PITCH_THRESHOLD or latest_y * error <= 0:
                    pid.reset()
                    break
                new = round(start + (target - start) * i / 4)
                if new != pitch:
                    set_pitch(new)
                    pitch = new
                if stop.wait(PITCH_TICK):
                    return

    def guarded(worker):
        try:
            worker()
        except BaseException as exc:
            errors.put(exc)
            stop.set()

    workers = []
    try:
        for worker in (yaw_loop, pitch_loop):
            thread = Thread(target=guarded, args=(worker,), name=worker.__name__)
            thread.start()
            workers.append(thread)
        seen = 0
        last_result = None
        report_at = monotonic() + 1
        missing = stale = gaps = sent = 0
        while not stop.is_set():
            stamp = monotonic()
            marker = detect()
            now = monotonic()
            # 单帧年龄从取帧前算。连续性比较相邻结果的完成时刻，
            # 避免把两帧的采集与处理耗时相加后当成一次超时。
            expired = now - stamp > MAX_AGE
            gap = last_result is not None and now - last_result > MAX_AGE
            missing += int(marker is None)
            stale += int(expired)
            gaps += int(gap)
            if marker is None or expired or gap:
                generation += 1
                seen = 0
            if now >= report_at:
                offset = None if marker is None else (
                    round(marker[0] - center[0] - YAW_TARGET_OFFSET_PX, 1),
                    round(marker[1] - center[1], 1))
                print(f"[静态] 误差px={offset} 未识别={missing} 过期={stale} "
                      f"长间隔={gaps} 分发={sent}", flush=True)
                report_at = now + 1
                missing = stale = gaps = sent = 0
            if marker is None or expired:
                last_result = None
                valid_until = 0.0
                continue
            last_result = now
            latest_y = marker[1] - center[1]
            valid_until = stamp + MAX_AGE
            seen += 1
            if seen < 2:
                continue
            sent += 1
            for box in (yaw_box, pitch_box):
                try:
                    box.get_nowait()
                except Empty:
                    pass
                box.put_nowait((generation, stamp, marker))
        if not errors.empty():
            raise errors.get()
    finally:
        stop.set()
        for thread in workers:
            thread.join()
