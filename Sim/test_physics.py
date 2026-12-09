import os
import time
import pybullet as p
import pybullet_data

URDF = os.path.join(os.path.dirname(__file__), "go1.urdf")

p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setAdditionalSearchPath(os.path.dirname(os.path.abspath(URDF)))
p.setGravity(0, 0, -9.81)
p.setTimeStep(1/500)

# Плоскость
plane = p.createCollisionShape(p.GEOM_PLANE)
p.createMultiBody(baseMass=0, baseCollisionShapeIndex=plane)

# Робот
robot = p.loadURDF(
    os.path.abspath(URDF),
    basePosition=[0, 0, 0.35],
    useFixedBase=True,
)

# Ищем FR_thigh_joint (id=3)
target_name = 'FR_thigh_joint'
target_id = None
for i in range(p.getNumJoints(robot)):
    info = p.getJointInfo(robot, i)
    if info[1].decode('utf-8') == target_name:
        target_id = i
        print(f"Найден {target_name}: id={i}, limits=[{info[8]}, {info[9]}], maxForce={info[10]}")
        break

# КАМЕРА: смотрим на правую переднюю ногу
p.resetDebugVisualizerCamera(
    cameraDistance=0.8, cameraYaw=45, cameraPitch=-30,
    cameraTargetPosition=[0.2, -0.1, 0.2]
)

# Проверка: начальный угол
q0, dq0, _, _ = p.getJointState(robot, target_id)
print(f"Начальный q={q0:+.4f}, dq={dq0:+.4f}")

# Фаза 1: держим ноль (позиционный контроль)
print("\n--- Фаза 1: POSITION_CONTROL, target=0.5, 200 шагов ---")
for i in range(200):
    p.setJointMotorControl2(
        robot, target_id,
        controlMode=p.POSITION_CONTROL,
        targetPosition=0.5,
        force=23.7,
    )
    p.stepSimulation()
    if i % 40 == 0:
        q, dq, _, tau = p.getJointState(robot, target_id)
        print(f"  шаг {i}: q={q:+.4f}, dq={dq:+.4f}")

# Фаза 2: чистый момент через TORQUE_CONTROL
print("\n--- Фаза 2: TORQUE_CONTROL, force=+5, 200 шагов ---")
for i in range(200):
    p.setJointMotorControl2(
        robot, target_id,
        controlMode=p.TORQUE_CONTROL,
        force=5.0,
    )
    p.stepSimulation()
    if i % 40 == 0:
        q, dq, _, tau = p.getJointState(robot, target_id)
        print(f"  шаг {i}: q={q:+.4f}, dq={dq:+.4f}")

print("\n--- Готово. Смотрите на окно PyBullet ---")
while p.isConnected():
    p.stepSimulation()
    time.sleep(1/240)