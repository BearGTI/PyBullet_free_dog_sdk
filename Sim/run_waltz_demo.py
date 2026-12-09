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

# Параметры вальса (ритм 3/4: РАЗ - ДВА - ТРИ)
WALTZ_BPM = 108.0                 # Темп классического венского/медленного вальса (ударов в минуту)
BEAT_DURATION = 60.0 / WALTZ_BPM  # Длительность одной доли (~0.55 сек)
BAR_DURATION = 3.0 * BEAT_DURATION  # Длительность одного такта «раз-два-три» (~1.66 сек)

BASE_HEIGHT = 0.275   # Базовая высота корпуса (м)
BOUNCE_AMP = 0.028    # Амплитуда плавного приседания на «РАЗ» и подъёма на «ДВА-ТРИ» (м)
SWAY_Y = 0.045        # Боковой шаг/качание в стороны (м)
STEP_X = 0.055        # Шаг вперёд-назад по квадрату вальса (м)
TURN_STEP = 0.045     # Величина разворота корпуса по кругу на каждом такте (м)
FOOT_LIFT = 0.045     # Высота подъёма лап над паркетом (м)

KP = 70.0
KD = 2.4


def leg_ik(x: float, y: float, z: float, is_right: bool):
    """Аналитическая обратная кинематика ноги Go1."""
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


def waltz_foot_offset(beat_phase: float, pair_id: int, bar_dir: float, lift: float):
    """
    Траектория стопы в 3-дольном такте вальса (beat_phase in [0, 3)):
      [0..1) — Счёт «РАЗ»: шаг первой диагональной пары + акцент
      [1..2) — Счёт «ДВА»: приставной шаг второй диагональной пары
      [2..3) — Счёт «ТРИ»: фиксация и плавное кружение
    """
    b = beat_phase % 3.0

    # Определяем, в какой доле переносится данная пара ног (0 или 1)
    if pair_id == 0:
        # Пара FR + RL шагает на «РАЗ» [0..1)
        if b < 1.0:
            s = b
            dx = -0.5 * STEP_X * bar_dir * math.cos(math.pi * s)
            dy = -0.5 * SWAY_Y * bar_dir * math.cos(math.pi * s)
            dz = lift * math.sin(math.pi * s)
        else:
            # Плавное проталкивание в течение «ДВА-ТРИ» [1..3)
            s = (b - 1.0) / 2.0
            dx = 0.5 * STEP_X * bar_dir * (1.0 - 2.0 * s)
            dy = 0.5 * SWAY_Y * bar_dir * (1.0 - 2.0 * s)
            dz = 0.0
    else:
        # Пара FL + RR шагает на «ДВА» [1..2)
        if 1.0 <= b < 2.0:
            s = b - 1.0
            dx = -0.5 * STEP_X * bar_dir * math.cos(math.pi * s)
            dy = -0.5 * SWAY_Y * bar_dir * math.cos(math.pi * s)
            dz = lift * math.sin(math.pi * s)
        else:
            # Опора на «ТРИ» и «РАЗ»
            s = ((b - 2.0) % 3.0) / 2.0
            dx = 0.5 * STEP_X * bar_dir * (1.0 - 2.0 * s)
            dy = 0.5 * SWAY_Y * bar_dir * (1.0 - 2.0 * s)
            dz = 0.0

    return dx, dy, dz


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
    x_bias = -0.015

    # (имя_ноги, правая_ли, номер_пары_вальса, знак_X_для_вращения, смещение_X)
    legs = [
        ('FR', True,  0,  1.0, x_bias),
        ('RL', False, 0, -1.0, x_bias - 0.01),
        ('FL', False, 1, -1.0, x_bias),
        ('RR', True,  1,  1.0, x_bias - 0.01),
    ]

    print("Вальс запущен! Темп:", WALTZ_BPM, "BPM (Раз - Два - Три). Нажмите Ctrl+C для выхода.")

    try:
        while True:
            t_start = time.perf_counter()

            # Первые 1.2 секунды — плавный выход в исходную позицию
            if t < 1.2:
                dance_ramp = 0.0
                dance_time = 0.0
            else:
                dance_time = t - 1.2
                dance_ramp = min(1.0, dance_time / 1.5)

            beat_phase = dance_time / BEAT_DURATION
            bar_index = int(beat_phase // 3.0)
            b_in_bar = beat_phase % 3.0

            # Чередуем направление квадрата вальса: такт вперёд-влево (+1), такт назад-вправо (-1)
            bar_dir = 1.0 if (bar_index % 2 == 0) else -1.0

            # Характерное волнообразное движение корпуса вальса:
            # на «РАЗ» лёгкое приседание (вниз), на «ДВА» и «ТРИ» плавный подъём
            z_wave = -BOUNCE_AMP * math.cos(2.0 * math.pi * (b_in_bar / 3.0)) * dance_ramp

            # Плавный крен корпуса (roll) в такт шагу
            body_roll_shift = 0.015 * math.sin(2.0 * math.pi * (b_in_bar / 3.0)) * bar_dir * dance_ramp

            q_targets = {}
            for prefix, is_right, pair_id, rot_sign, xb in legs:
                dx, dy, dz = waltz_foot_offset(
                    beat_phase=beat_phase,
                    pair_id=pair_id,
                    bar_dir=bar_dir,
                    lift=FOOT_LIFT * dance_ramp,
                )

                # Добавляем компонент плавного кружения (поворота) вокруг оси Z
                turn_dx = rot_sign * TURN_STEP * math.sin(2.0 * math.pi * (b_in_bar / 3.0)) * dance_ramp

                # Поправка высоты для крена корпуса
                roll_dz = body_roll_shift if is_right else -body_roll_shift

                q_hip, q_thigh, q_calf = leg_ik(
                    x=xb + (dx * dance_ramp) + turn_dx,
                    y=(dy * dance_ramp),
                    z=-BASE_HEIGHT - z_wave + roll_dz + dz,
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
        print("\nТанец окончен!")
    finally:
        conn.close()


if __name__ == '__main__':
    main()
