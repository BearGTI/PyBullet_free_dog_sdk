"""
Демо: 1:1 копия example_torque(lowlevel).py для PyBullet.
PD-регулятор в Python (torque=10*(0-q)+1*(0-dq), клип ±5),
Kp=0, Kd=4 (только демпфирование), tau передаётся в мотор.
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

d = {'FR_0':0, 'FR_1':1, 'FR_2':2, 'FL_0':3, 'FL_1':4, 'FL_2':5,
     'RR_0':6, 'RR_1':7, 'RR_2':8, 'RL_0':9, 'RL_1':10, 'RL_2':11}

PosStopF = math.pow(10, 9)
VelStopF = 16000.0
dt = 0.002
sin_count = 0
torque = 0.0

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
                  f"FR_1 q={lstate.motorState[d['FR_1']].q:+.3f} "
                  f"dq={lstate.motorState[d['FR_1']].dq:+.3f} "
                  f"tau={lstate.motorState[d['FR_1']].tauEst:+.3f}")

        if motiontime >= 500:
            sin_count += 1
            torque = (0 - lstate.motorState[d['FR_1']].q) * 10.0 + \
                     (0 - lstate.motorState[d['FR_1']].dq) * 1.0
            torque = np.fmin(np.fmax(torque, -5.0), 5.0)

            mCmdArr.setMotorCmd('FR_1', motorCmd(
                mode=MotorModeLow.Servo,
                q=PosStopF, dq=VelStopF,
                Kp=0, Kd=4,
                tau=torque))
            lcmd.motorCmd = mCmdArr

        conn.send(lcmd.buildCmd(debug=False))

except KeyboardInterrupt:
    print("\nStopped by user")
finally:
    conn.close()