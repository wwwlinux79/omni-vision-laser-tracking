"""三轮底盘手动起步测试。只测电机，不启动网页、摄像头、云台或激光。"""
import socket
import sys
from pathlib import Path

# ===== 在这里改参数。PWM 单位为百分比，默认值仅为试测起点 =====
PORT = "/dev/ttyACM0"
PULSE_MS = 2000
PWM = {
    "前": 50,
    "右前": 50,
    "右": 40,
    "右后": 40,
    "后": 40,
    "左后": 40,
    "左": 40,
    "左前": 40,
    "左转": 40,
    "右转": 40,
}
# ==========================================================

sys.path.insert(0, str(Path(__file__).resolve().parent / "动态追踪"))
import control as chassis

AXES = {
    "前": (0, 1, 0), "右前": (1, 1, 0),
    "右": (1, 0, 0), "右后": (1, -1, 0),
    "后": (0, -1, 0), "左后": (-1, -1, 0),
    "左": (-1, 0, 0), "左前": (-1, 1, 0),
    "左转": (0, 0, -1), "右转": (0, 0, 1),
}


def wheels(name, percent):
    # 按运动学比例缩放，使最大绝对占空比等于输入值，不叠加起转补偿。
    raw = chassis.wheel_duties(*AXES[name], speed=1, min_duty=0)
    peak = max(map(abs, raw))
    return tuple(round(v / peak * 65535 * percent / 100) for v in raw)


def main():
    if type(PULSE_MS) is not int or not 1 <= PULSE_MS <= 10000:
        raise SystemExit("PULSE_MS 请设为 1 到 1000 的整数")
    names = list(AXES)
    for i, name in enumerate(names, 1):
        print(f"{i:2}  {name}  {PWM[name]}%")
    print("输入编号或方向，空格后可指定本次百分比，如 3 45。q 退出。")
    while True:
        parts = input("方向 [PWM%] > ").split()
        if not parts:
            continue
        if parts[0].lower() == "q":
            return
        name = parts[0]
        if name in map(str, range(1, len(names) + 1)):
            name = names[int(name) - 1]
        if name not in AXES or len(parts) > 2:
            print("请按菜单输入")
            continue
        try:
            value = float(parts[1] if len(parts) == 2 else PWM[name])
            if not 0 < value <= 100:
                raise ValueError
        except (ValueError, TypeError):
            print("PWM 请填大于 0 至 100 的数字")
            continue
        duties = wheels(name, value)
        print(f"{name} {PULSE_MS}ms 三轮指令%={tuple(round(v*100/65535, 2) for v in duties)}")
        if input("确认周围空旷，按回车执行一次，其他输入取消 > ").strip():
            continue
        with socket.socket() as probe:
            if probe.connect_ex(("127.0.0.1", 8000)) == 0:
                print("8000 端口仍在使用，请先停止手机遥控服务，避免抢占串口")
                continue
        with chassis.connect_robot(PORT) as board:
            board.exec(f"_basic_robot.step({duties!r}, {PULSE_MS})")
        print("脉冲结束，已停车")


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("退出测试")
