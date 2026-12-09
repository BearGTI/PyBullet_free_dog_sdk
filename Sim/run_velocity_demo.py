"""
Демо: 1:1 копия example_velocity(lowlevel).py для PyBullet.
speed = 2*sin(3*pi*Tpi/2000), q=0, dq=speed, Kp=0, Kd=4, tau=0.
"""

import sys, os
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

import math
import pybullet as p
from ucl.lowCmd import lowCmd
from ucl.lowState import lowState
from ucl.complex import motorCmd, motorCmdArray
from ucl.enums import MotorModeLow
from pybullet_connection import PyBulletConnection

d = {'FR_0':0, 'FR_1':1, 'FR_2':2, 'FL_0':3, 'FL_1':4, 'FL_2':5,
     'RR_0':6, 'RR_1':7, 'RR_2':8, 'RL_0':9, 'RL_1':10, 'RL_2':11}

dt = 0.002
URDF_PATH = os.path.join(os.path.dirname(__file__), "go1.urdf")

conn = PyBulletConnection(URDF_PATH, gui=True)
conn.startRecv()

p.resetDebugVisualizerCamera(cameraDistance=1.2, cameraYaw=-45, cameraPitch=-25,
                              cameraTargetPosition=[0.2, 0.1, 0.3])

lcmd = lowCmd()
lstate = lowState()
mCmdArr = motorCmdArray()

Tpi = 0
motiontime = 0
speed = 0.0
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
                  f"FL_2 q={lstate.motorState[d['FL_2']].q:+.3f} "
                  f"dq={lstate.motorState[d['FL_2']].dq:+.3f}")

        if motiontime >= 500:
            speed = 2 * math.sin(3 * math.pi * Tpi / 2000.0)
            mCmdArr.setMotorCmd('FL_2', motorCmd(
                mode=MotorModeLow.Servo,
                q=0, dq=speed,
                Kp=0, Kd=4,
                tau=0.0))
            lcmd.motorCmd = mCmdArr
            Tpi += 1

        conn.send(lcmd.buildCmd(debug=False))

except KeyboardInterrupt:
    print("\nStopped by user")
finally:
    conn.close()