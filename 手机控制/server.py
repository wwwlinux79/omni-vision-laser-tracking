"""Serve the phone controller and serialize access to the robot hardware."""

import argparse
import json
import signal
import subprocess
import sys
from contextlib import ExitStack
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from math import hypot
from pathlib import Path
from runpy import run_path
from secrets import token_hex
from threading import Event, Lock, Thread
from time import monotonic

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "动态追踪"))

import control as chassis
from laser_aiming import FORWARD_DURATION

MANUAL_LEASE = 0.40
TRACKING_LEASE = 2.0
MOTOR_WATCHDOG_MS = 220
TICK = 0.05
LEFT_STRAFE_TRIM = 0.045
BACKWARD_WHEEL_SCALE = (1.0, 0.83, 1.0)
# (Clockwise correction, lateral scale, wheel 3 gain) at 45°, by (right, forward).
DIAGONAL_CALIBRATION = {
    (False, True): (-0.043, 0.945, 1.0),
    (True, True): (0.072, 0.94, 1.22),
    (False, False): (-0.063, 1.0, 1.0),
    (True, False): (0.066, 0.955, 1.0),
}
TRACKING_MODES = ("static", "forward", "left", "right", "moving")
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}
ZERO = (0.0, 0.0, 0.0)


class CommandError(Exception):
    def __init__(self, message, status=400):
        super().__init__(message)
        self.status = status


def drive_axes(payload):
    axes = tuple(payload.get(key) for key in ("x", "y", "yaw"))
    if any(type(axis) not in (int, float) or not -1 <= axis <= 1 for axis in axes):
        raise CommandError("无效的摇杆坐标")
    right, forward, yaw = axes
    if yaw and (right or forward):
        raise CommandError("请分别操作平移和原地旋转")
    magnitude = max(1, hypot(right, forward))
    return right / magnitude, forward / magnitude, yaw


class RobotController:
    def __init__(self, options):
        self.options = options
        basic = run_path(str(ROOT / "基本功能" / "control.py"))
        self.calibrated_strafe = basic["calibrated_strafe_axes"]
        self.strafe_trims = (LEFT_STRAFE_TRIM, basic["MANUAL_STRAFE_YAW_TRIMS"][1])
        self.strafe_ramp = basic["STRAFE_MIN_DUTY_RAMP"]
        self.forward_scale = basic["FORWARD_WHEEL_SCALE"]
        self.translation_speed = basic["TRANSLATION_SPEED"]
        self.translation_min_duty = self.translation_speed * basic["TRANSLATION_START_FRACTION"]
        self.lock = Lock()
        self.closed = Event()
        self.instance = token_hex(8)
        self.mode = "idle"
        self.revision = 0
        self.owner = None
        self.axes = ZERO
        self.expires = 0.0
        self.notice = ""
        self.worker = Thread(target=self.run, name="robot-controller")
        self.worker.start()

    def state(self, client):
        return {
            "mode": self.mode, "revision": self.revision, "instance": self.instance,
            "owned": self.owner is not None and self.owner == client,
            "notice": self.notice,
            "forwardSeconds": self.options.forward_seconds,
            "strafeSeconds": self.options.strafe_seconds,
        }

    def status(self, client):
        with self.lock:
            return self.state(client)

    def stop_locked(self, notice):
        self.revision += 1
        self.axes = ZERO
        self.owner = None
        self.notice = notice
        if self.mode != "idle":
            self.mode = "stopping"

    def expire_locked(self, now):
        if self.owner is not None and now >= self.expires:
            self.stop_locked("控制信号中断，已停止")

    def command(self, payload):
        action = payload.get("action")
        client = payload.get("client")
        revision = payload.get("revision")
        if not isinstance(client, str) or not 1 <= len(client) <= 64:
            raise CommandError("无效的控制会话")
        now = monotonic()
        with self.lock:
            self.expire_locked(now)
            if action == "stop":
                self.stop_locked("停车")
            else:
                if (payload.get("instance") != self.instance or type(revision) is not int
                        or revision != self.revision):
                    raise CommandError("控制状态已变化，请重试", 409)
                if self.owner is not None and self.owner != client:
                    raise CommandError("另一台设备正在控制小车", 409)
                if action == "release" and self.mode in ("idle", "manual"):
                    self.stop_locked("")
                elif action == "drive" and self.mode in ("idle", "manual"):
                    self.axes = drive_axes(payload)
                    self.mode = "manual"
                    self.owner = client
                    self.expires = now + MANUAL_LEASE
                    self.notice = ""
                elif action == "track" and self.mode == "idle":
                    mode = payload.get("mode")
                    if mode not in TRACKING_MODES:
                        raise CommandError("无效的追踪路线")
                    self.mode = mode
                    self.owner = client
                    self.expires = now + TRACKING_LEASE
                    self.notice = ""
                    self.revision += 1
                elif action == "keepalive" and self.mode in TRACKING_MODES:
                    self.expires = now + TRACKING_LEASE
                elif action in ("release", "drive", "track", "keepalive"):
                    raise CommandError("当前动作正在运行或停止", 409)
                else:
                    raise CommandError("未知指令")
            return self.state(client)

    def drive(self, board, axes):
        right, forward, yaw = axes
        if yaw:
            chassis.set_motion(board, axes, speed=0.60, min_duty=0.40,
                               timeout_ms=MOTOR_WATCHDOG_MS, min_duty_ramp=0.25)
            return
        # Blend the cardinal calibrations by direction, independently of stick travel.
        lateral = abs(right) / (abs(right) + abs(forward))
        diagonal_weight = (4 * lateral * (1 - lateral)) ** 2
        yaw_trim, lateral_scale, third_wheel_gain = DIAGONAL_CALIBRATION[(right > 0, forward > 0)]
        strength = hypot(right, forward)
        if lateral_scale != 1.0 and diagonal_weight:
            right *= 1 + (lateral_scale - 1) * diagonal_weight
            scale = strength / hypot(right, forward)
            right, forward = right * scale, forward * scale
            lateral = abs(right) / (abs(right) + abs(forward))
        trim = self.calibrated_strafe((right, 0, 0), trims=self.strafe_trims)[2] * lateral
        trim += yaw_trim * diagonal_weight * strength
        longitudinal_scale = self.forward_scale if forward >= 0 else BACKWARD_WHEEL_SCALE
        first, second, third = (1 + (scale - 1) * (1 - lateral) for scale in longitudinal_scale)
        wheel_scale = (first, second, third * (1 + (third_wheel_gain - 1) * diagonal_weight))
        min_duty_ramp = 0.30 + (self.strafe_ramp - 0.30) * lateral
        chassis.set_motion(board, (right, forward, trim),
                           speed=self.translation_speed, min_duty=self.translation_min_duty,
                           wheel_scale=wheel_scale, timeout_ms=MOTOR_WATCHDOG_MS,
                           min_duty_ramp=min_duty_ramp)

    def tracking_command(self, mode):
        if mode == "moving":
            return [sys.executable, "-u", str(ROOT / "移动追踪" / "demo.py"),
                    "--port", self.options.port, "--marker-id", str(self.options.marker_id)]
        directory = "静态追踪" if mode == "static" else "动态追踪"
        args = [sys.executable, "-u", str(ROOT / directory / "control.py"), "laser-aim",
                "--port", self.options.port, "--marker-id", str(self.options.marker_id),
                "--pitch-us", "1050" if mode == "static" else "1000"]
        if mode == "static":
            args.extend(("--speed", "0.6"))
        else:
            args.extend(("--seconds", str(self.options.forward_seconds)))
            if mode in ("left", "right"):
                args.extend((f"--{mode}-seconds", str(self.options.strafe_seconds)))
        return args

    def finish_locked(self, notice):
        self.stop_locked(notice)
        self.mode = "idle"

    def run(self):
        child = None
        interrupted_at = None
        devices = ExitStack()
        board = None
        moving = False
        try:
            while not self.closed.wait(TICK):
                with self.lock:
                    self.expire_locked(monotonic())
                    mode, axes, revision = self.mode, self.axes, self.revision
                try:
                    if child is not None:
                        result = child.poll()
                        if result is not None:
                            with self.lock:
                                notice = self.notice if self.mode == "stopping" else (
                                    "追踪结束" if result == 0 else "追踪失败，请查看树莓派终端")
                                self.finish_locked(notice)
                            child = None
                            interrupted_at = None
                        elif mode == "stopping":
                            if interrupted_at is None:
                                child.send_signal(signal.SIGINT)
                                interrupted_at = monotonic()
                            elif monotonic() - interrupted_at >= 5:
                                child.kill()
                    elif mode == "stopping":
                        if moving:
                            chassis.stop_motion(board)
                            moving = False
                        with self.lock:
                            self.mode = "idle"
                    elif mode in TRACKING_MODES:
                        if board is not None:
                            devices.close()
                            board = None
                            moving = False
                        with self.lock:
                            self.expire_locked(monotonic())
                            if self.mode == mode and self.revision == revision:
                                child = subprocess.Popen(self.tracking_command(mode))
                    elif mode == "manual":
                        if axes != ZERO:
                            if board is None:
                                board = devices.enter_context(chassis.connect_robot(self.options.port))
                            with self.lock:
                                self.expire_locked(monotonic())
                                axes = self.axes if self.mode == "manual" else ZERO
                            if axes != ZERO:
                                self.drive(board, axes)
                                moving = True
                        if axes == ZERO and moving:
                            chassis.stop_motion(board)
                            moving = False
                except Exception as error:
                    print(f"小车控制失败：{error}", file=sys.stderr, flush=True)
                    try:
                        devices.close()
                    except Exception as close_error:
                        print(f"关闭串口失败：{close_error}", file=sys.stderr, flush=True)
                    board = None
                    moving = False
                    with self.lock:
                        self.finish_locked("控制失败，请查看树莓派终端")
        finally:
            if child is not None and child.poll() is None:
                if interrupted_at is None:
                    child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
            devices.close()

    def close(self):
        self.closed.set()
        self.worker.join()


class ControlHandler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(3)

    def reply(self, status, content_type, content):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(content)

    def send_json(self, status, payload):
        self.reply(status, "application/json; charset=utf-8",
                   json.dumps(payload, ensure_ascii=False).encode())

    def do_GET(self):
        if self.path == "/api/status":
            self.send_json(200, self.server.robot.status(self.headers.get("X-Controller")))
        elif self.path in ASSETS:
            filename, content_type = ASSETS[self.path]
            self.reply(200, content_type, (HERE / filename).read_bytes())
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != "/api/command":
            self.send_error(404)
            return
        try:
            # Browser control is served from the same origin as its API.
            origin = self.headers.get("Origin")
            host = self.headers.get("Host")
            if origin and origin != f"http://{host}":
                raise CommandError("控制指令必须来自本页面", 403)
            if self.headers.get_content_type() != "application/json":
                raise CommandError("指令格式必须为 JSON", 415)
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 1024:
                raise CommandError("指令长度无效")
            payload = json.loads(self.rfile.read(length))
            if not isinstance(payload, dict):
                raise CommandError("指令格式无效")
            self.send_json(200, self.server.robot.command(payload))
        except (ValueError, UnicodeError):
            self.send_json(400, {"error": "指令格式无效"})
        except CommandError as error:
            self.send_json(error.status, {"error": str(error)})

    def log_request(self, code="-", size="-"):
        if str(code).startswith("5"):
            super().log_request(code, size)


def interrupt(_signal, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description="手机浏览器控制三轮全向小车")
    parser.add_argument("--port", default="/dev/ttyACM0", help="Pico 串口")
    parser.add_argument("--bind", default="0.0.0.0", help="网页监听地址")
    parser.add_argument("--http-port", type=int, default=8000, help="网页端口")
    parser.add_argument("--marker-id", type=int, default=0, choices=range(50), metavar="0–49")
    parser.add_argument("--forward-seconds", type=float, default=FORWARD_DURATION)
    parser.add_argument("--strafe-seconds", type=float, default=1.0)
    options = parser.parse_args()
    for name in ("forward_seconds", "strafe_seconds"):
        if not 0.001 <= getattr(options, name) <= chassis.MAX_STEP_MS / 1000:
            parser.error(f"--{name.replace('_', '-')} 超出允许的秒数范围")
    if not 1 <= options.http_port <= 65535:
        parser.error("--http-port 必须在 1 到 65535 之间")

    signal.signal(signal.SIGTERM, interrupt)
    with ThreadingHTTPServer((options.bind, options.http_port), ControlHandler) as server:
        server.robot = RobotController(options)
        print(f"手机控制已启动，监听 http://{options.bind}:{options.http_port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.robot.close()


if __name__ == "__main__":
    main()
