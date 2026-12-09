import os
import sys
import math
import time

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(CURRENT_DIR, '..')))
sys.path.insert(0, CURRENT_DIR)

from pybullet_connection import PyBulletConnection
from ucl.enums import MotorModeLow
from ucl.lowCmd import lowCmd
from ucl.lowState import lowState

# Геометрия ног Unitree Go1 (м)
L_HIP = 0.080
L_THIGH = 0.213
L_CALF = 0.213

# Поза стоя (рабочая)
STAND_FRONT = (-0.015, 0.0, -0.275)  # x, y, z передних стоп относительно плеч
STAND_REAR  = (-0.025, 0.0, -0.275)  # x, y, z задних стоп относительно тазобедренных суставов

# Поза сидя («по-собачьи»):
# Задние ноги полностью сгибаются и уходят чуть вперёд под корпус, таз опускается вниз.
# Передние ноги выпрямляются и упираются в пол перед грудью, поднимая переднюю часть корпуса.
SIT_FRONT = (-0.015, 0.0, -0.345)   # было 0.045 — передние лапы сдвинуты назад под грудь
SIT_REAR  = (0.025,  0.0, -0.105)   # было 0.085 — задние лапы отодвинуты дальше назад

KP = 75.0
KD = 2.5


def leg_ik(x: float, y: float, z: float, is_right: bool):
    """Аналитическая обратная кинематика одной ноги Go1."""
    side = -1.0 if is_right else 1.0
    y_target = y + side * L_HIP

    yz_dist_sq = y_target * y_target + z * z
    r_yz = math.sqrt(max(yz_dist_sq - L_HIP * L_HIP, 1e-6))
    q_hip = math.atan2(y_target, -z) - math.atan2(side * L_HIP, r_yz)

    r_leg_sq = x * x + r_yz * r_yz
    max_reach = (L_THIGH + L_CALF) * 0.992
    min_reach = abs(L_THIGH - L_CALF) + 0.015
    r_leg = max(min_reach, min(max_reach, math.sqrt(r_leg_sq)))

    cos_knee = (r_leg * r_leg - L_THIGH * L_THIGH - L_CALF * L_CALF) / (2.0 * L_THIGH * L_CALF)
    cos_knee = max(-1.0, min(1.0, cos_knee))
    q_calf = -math.acos(cos_knee)

    alpha = math.atan2(-x, r_yz)
    beta = math.acos(max(-1.0, min(1.0, (r_leg * r_leg + L_THIGH * L_THIGH - L_CALF * L_CALF) / (2.0 * L_THIGH * r_leg))))
    q_thigh = alpha + beta

    return q_hip, q_thigh, q_calf


def smoothstep(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def lerp_tuple(a, b, alpha: float):
    return tuple(a[i] + (b[i] - a[i]) * alpha for i in range(3))


def build_cmd_packet(q_targets: dict, kp: float, kd: float) -> bytes:
    cmd = lowCmd()
    cmd.head = bytes.fromhex('FEEF')
    cmd.levelFlag = 0xff

    for key, q_des in q_targets.items():
        m = getattr(cmd.motorCmd, key)
        m.mode = MotorModeLow.Servo
        m.q = float(q_des)
        m.dq = 0.0
        m.Kp = float(kp)
        m.Kd = float(kd)
        m.tau = 0.0

    return cmd.buildCmd(debug=False)


def main():
    urdf_path = os.path.join(CURRENT_DIR, 'go1.urdf')
    conn = PyBulletConnection(urdf_path, gui=True, physics_window=True)
    conn.startRecv()

    dt = 0.002
    t = 0.0

    print("Сценарий запущен:")
    print("  0.0 - 1.5 сек : уверенная стойка")
    print("  1.5 - 3.5 сек : плавная посадка «сидеть»")
    print("  3.5+ сек      : сидит и удерживает позу (нажмите Ctrl+C для выхода)")

    try:
        while True:
            t_start = time.perf_counter()

            # Коэффициент перехода из стойки в позу «сидя» (от 0.0 до 1.0)
            sit_alpha = smoothstep((t - 1.5) / 2.0)

            front_xyz = lerp_tuple(STAND_FRONT, SIT_FRONT, sit_alpha)
            rear_xyz  = lerp_tuple(STAND_REAR,  SIT_REAR,  sit_alpha)

            # После посадки делаем задние суставы чуть мягче, чтобы робот комфортно опирался на задние голени
            cur_kp = KP - 20.0 * sit_alpha

            q_targets = {}
            for prefix in ['FR', 'FL', 'RR', 'RL']:
                is_right = prefix in ('FR', 'RR')
                is_front = prefix in ('FR', 'FL')

                tx, ty, tz = front_xyz if is_front else rear_xyz
                q_hip, q_thigh, q_calf = leg_ik(tx, ty, tz, is_right=is_right)

                q_targets[f'{prefix}_0'] = q_hip
                q_targets[f'{prefix}_1'] = q_thigh
                q_targets[f'{prefix}_2'] = q_calf

            conn.send(build_cmd_packet(q_targets, cur_kp, KD))

            packets = conn.getData()
            if packets:
                state = lowState()
                state.parseData(packets[-1])

            t += dt
            elapsed = time.perf_counter() - t_start
            if elapsed < dt:
                time.sleep(dt - elapsed)

    except KeyboardInterrupt:
        print("\nОстановка симуляции...")
    finally:
        conn.close()


if __name__ == '__main__':
    main()
