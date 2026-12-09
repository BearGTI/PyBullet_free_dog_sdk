import os
import sys
import math
import time
import numpy as np

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(CURRENT_DIR, '..')))
sys.path.insert(0, CURRENT_DIR)

from pybullet_connection import PyBulletConnection
from ucl.enums import MotorModeLow
from ucl.lowCmd import lowCmd
from ucl.lowState import lowState

L_HIP = 0.080
L_THIGH = 0.213
L_CALF = 0.213

STAND_HEIGHT = 0.27
STEP_LENGTH = 0.12
STEP_HEIGHT = 0.055
STEP_FREQ = 2.2

KP = 65.0
KD = 2.2


def leg_ik(x: float, y: float, z: float, is_right: bool):
    side = -1.0 if is_right else 1.0
    y_target = y + side * L_HIP

    yz_dist_sq = y_target * y_target + z * z
    r_yz = math.sqrt(max(yz_dist_sq - L_HIP * L_HIP, 1e-6))
    q_hip = math.atan2(y_target, -z) - math.atan2(side * L_HIP, r_yz)

    r_leg_sq = x * x + r_yz * r_yz
    max_reach = (L_THIGH + L_CALF) * 0.995
    min_reach = abs(L_THIGH - L_CALF) + 0.01
    r_leg = max(min_reach, min(max_reach, math.sqrt(r_leg_sq)))

    cos_knee = (r_leg * r_leg - L_THIGH * L_THIGH - L_CALF * L_CALF) / (2.0 * L_THIGH * L_CALF)
    cos_knee = max(-1.0, min(1.0, cos_knee))
    q_calf = -math.acos(cos_knee)

    alpha = math.atan2(-x, r_yz)
    beta = math.acos(max(-1.0, min(1.0, (r_leg * r_leg + L_THIGH * L_THIGH - L_CALF * L_CALF) / (2.0 * L_THIGH * r_leg))))
    q_thigh = alpha + beta

    return q_hip, q_thigh, q_calf


def swing_stance_trajectory(phase: float, step_len: float, step_h: float):
    phase = phase % 1.0
    if phase < 0.5:
        s = phase / 0.5
        dx = -0.5 * step_len * math.cos(math.pi * s)
        dz = step_h * math.sin(math.pi * s)
    else:
        s = (phase - 0.5) / 0.5
        dx = 0.5 * step_len * (1.0 - 2.0 * s)
        dz = 0.0
    return dx, dz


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
    conn = PyBulletConnection(urdf_path, gui=True)
    conn.open_leg_visualizer()
    conn.startRecv()

    dt = 0.002
    t = 0.0
    x_bias = -0.015

    leg_config = [
        ('FR', True,  0.0, x_bias),
        ('FL', False, 0.5, x_bias),
        ('RR', True,  0.5, x_bias - 0.01),
        ('RL', False, 0.0, x_bias - 0.01),
    ]

    print("Запуск походки (рысь). Нажмите Ctrl+C для остановки.")

    try:
        while True:
            t_start = time.perf_counter()

            if t < 1.5:
                cur_step_len = 0.0
                cur_step_h = 0.0
            else:
                walk_ramp = min(1.0, (t - 1.5) / 1.0)
                cur_step_len = STEP_LENGTH * walk_ramp
                cur_step_h = STEP_HEIGHT * walk_ramp

            q_targets = {}
            phase_base = (t - 1.5) * STEP_FREQ if t >= 1.5 else 0.0

            for prefix, is_right, phase_offset, xb in leg_config:
                dx, dz = swing_stance_trajectory(
                    phase_base + phase_offset, cur_step_len, cur_step_h
                )
                q_hip, q_thigh, q_calf = leg_ik(
                    x=xb + dx,
                    y=0.0,
                    z=-STAND_HEIGHT + dz,
                    is_right=is_right,
                )
                q_targets[f'{prefix}_0'] = q_hip
                q_targets[f'{prefix}_1'] = q_thigh
                q_targets[f'{prefix}_2'] = q_calf

            conn.send(build_cmd_packet(q_targets, KP, KD))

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
