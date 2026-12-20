"""Latest-frame handoff and bounded PID for the moving demo."""
from queue import Empty, Queue
from threading import Event, Thread
from time import monotonic

MAX_AGE = 0.15
# Gains in normalized yaw / pixel and servo microseconds / pixel.
YAW_PID = (0.003, 0.0006, 0.00022)
PITCH_PID = (0.12, 0.04, 0.018)


class PID:
    def __init__(self, gains, limit, deadband):
        self.kp, self.ki, self.kd = gains
        self.limit, self.deadband = limit, deadband
        self.reset()

    def reset(self):
        self.previous = None
        self.integral = self.rate = 0.0

    def update(self, error, now):
        if abs(error) <= self.deadband:
            self.reset()
            return 0.0
        if self.previous:
            old, then = self.previous
            dt = now - then
            if old * error <= 0 or not 0.001 < dt < 0.3:
                self.reset()
            else:
                self.rate += dt / (0.15 + dt) * ((error - old) / dt - self.rate)
                bound = self.limit * 0.2
                self.integral = max(-bound, min(bound, self.integral + self.ki*error*dt))
        self.previous = error, now
        value = self.kp * error + self.integral + self.kd * self.rate
        if abs(value) >= self.limit:
            self.integral = 0.0
        if value * error < 0:
            return 0.0
        return max(-self.limit, min(self.limit, value))


def replace(box, item):
    try:
        box.get_nowait()
    except Empty:
        pass
    box.put_nowait(item)


class Feedback:
    """Camera and tilt workers. Only the caller accesses the chassis UART."""
    def __init__(self, detect, tilt, pitch, bounds, step):
        self.detect, self.tilt = detect, tilt
        self.pitch, self.bounds, self.step = pitch, bounds, step
        self.frames, self.targets = Queue(1), Queue(1)
        self.stop = Event()
        self.errors = Queue()
        self.epoch = 0
        self.threads = []

    def start(self):
        for task in (self.capture, self.servo):
            thread = Thread(target=self.guard, args=(task,), name=task.__name__)
            thread.start()
            self.threads.append(thread)

    def guard(self, task):
        try:
            task()
        except BaseException as exc:
            self.errors.put(exc)
            self.stop.set()

    def capture(self):
        while not self.stop.is_set():
            stamp = monotonic()
            marker = self.detect()
            if marker is None or monotonic() - stamp > MAX_AGE:
                self.epoch += 1
                marker = None
            replace(self.frames, (self.epoch, stamp, marker))

    def read(self):
        if self.stop.is_set():
            raise self.errors.get_nowait()
        try:
            return self.frames.get(timeout=MAX_AGE)
        except Empty:
            return self.epoch, monotonic() - MAX_AGE, None

    def servo(self):
        pid = PID(PITCH_PID, self.step, 5)
        previous = None
        while not self.stop.is_set():
            try:
                epoch, stamp, error = self.targets.get(timeout=0.05)
            except Empty:
                continue
            if previous != epoch:
                pid.reset()
                previous = epoch
            if self.epoch != epoch or monotonic() - stamp > MAX_AGE:
                continue
            base = self.pitch
            delta = pid.update(error, stamp)
            for i in range(1, 5):
                if self.stop.is_set() or self.epoch != epoch or monotonic() - stamp > MAX_AGE:
                    break
                target = max(self.bounds[0], min(self.bounds[1], base + round(i*delta/4)))
                if target != self.pitch:
                    self.tilt(target)
                    self.pitch = target
                if self.stop.wait(0.02):
                    return

    def close(self):
        self.stop.set()
        for thread in self.threads:
            thread.join()
