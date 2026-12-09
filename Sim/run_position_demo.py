"""
Демо: 1:1 копия example_position(lowlevel).py для PyBullet.
sin_mid_q = [0, 1.2, -2.0], Kp=[5,5,5], Kd=[1,1,1], tau=[-0.65, 0, 0].
Запуск из папки sim: python run_position_demo.py
"""

import sys, os
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import math
import numpy as np
import pybullet as p

from ucl.lowCmd import lowCmd
from ucl.lowState import lowState
from ucl.complex import motorCmd, motorCmdArray
from ucl.enums import MotorModeLow

from pybullet_connection import PyBulletConnection


def jointLinearInterpolation(initPos, targetPos, rate):
    rate = np.fmin(np.fmax(rate, 0.0), 1.0)
    return initPos * (1 - rate) + targetPos * rate


d = {'FR_0':0,'FR_1':1,'FR_2':2,
     'FL_0':3,'FL_1':4,'FL_2':5,
     'RR_0':6,'RR_1':7,'RR_2':8,
     'RL_0':9,'RL_1':10,'RL_2':11}

PosStopF = math.pow(10, 9)
VelStopF = 16000.0
dt = 0.002
sin_mid_q = [0.0, 1.2, -2.0]
qInit = [0.0, 0.0, 0.0]
qDes  = [0.0, 0.0, 0.0]
sin_count = 0
rate_count = 0
Kp = [0.0, 0.0, 0.0]
Kd = [0.0, 0.0, 0.0]

URDF_PATH = os.path.join(os.path.dirname(__file__), "go1.urdf")
conn = PyBulletConnection(URDF_PATH, gui=True)
conn.startRecv()

p.resetDebugVisualizerCamera(
    cameraDistance=1.2, cameraYaw=45, cameraPitch=-25,
    cameraTargetPosition=[0.2, -0.1, 0.3],
)

lcmd = lowCmd()
lstate = lowState()
mCmdArr = motorCmdArray()

# Инициализация (как в оригинале)
conn.send(lcmd.buildCmd(debug=False))
for paket in conn.getData():
    lstate.parseData(paket)
    print(f"Init OK. MotorState FR_0 q={lstate.motorState[d['FR_0']].q:+.3f}")

motiontime = 0
try:
    while True:
        if not p.isConnected(conn.client):
            print("\n[Симулятор закрыт]")
            break

        motiontime += 1

        for paket in conn.getData():
            lstate.parseData(paket)

        if motiontime % 100 == 0:
            print(f"[t={motiontime*dt:.1f}s] "
                  f"FR_0 q={lstate.motorState[d['FR_0']].q:+.3f} "
                  f"FR_1 q={lstate.motorState[d['FR_1']].q:+.3f} "
                  f"FR_2 q={lstate.motorState[d['FR_2']].q:+.3f}")

        # 1) Запоминаем стартовую позу (как в оригинале)
        if 0 <= motiontime < 10:
            qInit[0] = lstate.motorState[d['FR_0']].q
            qInit[1] = lstate.motorState[d['FR_1']].q
            qInit[2] = lstate.motorState[d['FR_2']].q

        # 2) Интерполяция к стартовой позе с Kp Kd
        if 10 <= motiontime < 400:
            rate_count += 1
            rate = rate_count / 200.0
            Kp = [5.0, 5.0, 5.0]
            Kd = [1.0, 1.0, 1.0]
            qDes[0] = jointLinearInterpolation(qInit[0], sin_mid_q[0], rate)
            qDes[1] = jointLinearInterpolation(qInit[1], sin_mid_q[1], rate)
            qDes[2] = jointLinearInterpolation(qInit[2], sin_mid_q[2], rate)

        # 3) Синусоида вокруг позы
        freq_Hz = 1
        freq_rad = freq_Hz * 2 * math.pi
        t = dt * sin_count
        if motiontime >= 400:
            sin_count += 1
            sin_joint1 = 0.6 * math.sin(t * freq_rad)
            sin_joint2 = -0.9 * math.sin(t * freq_rad)
            qDes[0] = sin_mid_q[0]
            qDes[1] = sin_mid_q[1] + sin_joint1
            qDes[2] = sin_mid_q[2] + sin_joint2

        # 4) Отправляем как в оригинале: tau=-0.65 на FR_0, Kp/Kd как в SDK
        mCmdArr.setMotorCmd('FR_0', motorCmd(
            mode=MotorModeLow.Servo, q=qDes[0], dq=0,
            Kp=Kp[0], Kd=Kd[0], tau=-0.65))
        mCmdArr.setMotorCmd('FR_1', motorCmd(
            mode=MotorModeLow.Servo, q=qDes[1], dq=0,
            Kp=Kp[1], Kd=Kd[1], tau=0.0))
        mCmdArr.setMotorCmd('FR_2', motorCmd(
            mode=MotorModeLow.Servo, q=qDes[2], dq=0,
            Kp=Kp[2], Kd=Kd[2], tau=0.0))
        lcmd.motorCmd = mCmdArr
        conn.send(lcmd.buildCmd(debug=False))

except KeyboardInterrupt:
    print("\nStopped by user")
finally:
    conn.close()