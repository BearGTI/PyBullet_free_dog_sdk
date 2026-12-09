"""
Диагностика URDF: почему сустав не двигается.
Запуск: python test_urdf.py
"""

import os
import time
import pybullet as p
import pybullet_data

URDF = os.path.join(os.path.dirname(__file__), "go1.urdf")

# --- Инициализация ---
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
    flags=0,  # БЕЗ самоколлизии на старте
)

# Собираем информацию о суставах
print("\n=== СУСТАВЫ ===")
for i in range(p.getNumJoints(robot)):
    info = p.getJointInfo(robot, i)
    name = info[1].decode('utf-8')
    jtype = info[2]
    lower, upper = info[8], info[9]
    max_force = info[10]
    axis = info[13]
    parent = info[16]
    
    # Показываем только револьверные суставы
    if jtype == p.JOINT_REVOLUTE:
        print(f"  [{i:2d}] {name:20s} axis={axis} limit=[{lower:+.2f},{upper:+.2f}] effort={max_force:.1f}")

# Найдём FR_thigh_joint
target_name = 'FR_thigh_joint'
target_id = None
for i in range(p.getNumJoints(robot)):
    if p.getJointInfo(robot, i)[1].decode('utf-8') == target_name:
        target_id = i
        break

if target_id is None:
    print("FR_thigh_joint не найден!")
    p.disconnect()
    exit(1)

print(f"\n=== Тест сустава {target_name} (id={target_id}) ===")

# Проверим лимиты в PyBullet
info = p.getJointInfo(robot, target_id)
print(f"  axis            = {info[13]}")
print(f"  limits          = [{info[8]:.3f}, {info[9]:.3f}]")
print(f"  max_force       = {info[10]:.2f}")
print(f"  parent_link     = {info[16]}")

# Проверим динамику
dyn = p.getDynamicsInfo(robot, target_id)
print(f"  mass            = {dyn[0]:.4f} kg")
print(f"  lateral_friction= {dyn[1]:.4f}")
print(f"  joint_damping   = {dyn[6]:.4f}" if len(dyn) > 6 else "")
print(f"  joint_friction  = {dyn[7]:.4f}" if len(dyn) > 7 else "")

# Проверим, есть ли контакт звена с чем-то
print("\n--- Проверка контактов ---")
contacts = p.getContactPoints(robot, robot)
if contacts:
    print(f"  Есть {len(contacts)} контактов между звеньями робота!")
    for c in contacts[:5]:
        link_a = c[3]
        link_b = c[4]
        print(f"    link_a={link_a} <-> link_b={link_b}")
else:
    print("  Контактов нет — сустав не блокирован коллизией")

# --- Тест 1: чистый TORQUE_CONTROL ---
print("\n=== ТЕСТ 1: TORQUE_CONTROL +5 Н·м, 1000 шагов (2 с) ===")
q0, _, _, _ = p.getJointState(robot, target_id)
print(f"  q_start = {q0:+.4f}")

for i in range(1000):
    p.setJointMotorControl2(
        robot, target_id,
        controlMode=p.VELOCITY_CONTROL,
        force=0,  # отключаем встроенный мотор
    )
    p.setJointMotorControl2(
        robot, target_id,
        controlMode=p.TORQUE_CONTROL,
        force=5.0,
    )
    p.stepSimulation()
    if i % 100 == 0:
        q, dq, _, _ = p.getJointState(robot, target_id)
        print(f"  шаг {i:4d}: q={q:+.4f}, dq={dq:+.4f}")

q_final, _, _, _ = p.getJointState(robot, target_id)
print(f"  q_final = {q_final:+.4f}, дельта = {q_final - q0:+.4f}")
print(f"  {'✅ СУСТАВ ДВИГАЕТСЯ' if abs(q_final - q0) > 0.01 else '❌ СУСТАВ НЕ ДВИГАЕТСЯ'}")

# --- Тест 2: POSITION_CONTROL ---
print("\n=== ТЕСТ 2: POSITION_CONTROL target=1.0, 1000 шагов (2 с) ===")
p.resetJointState(robot, target_id, 0.0, 0.0)
for i in range(1000):
    p.setJointMotorControl2(
        robot, target_id,
        controlMode=p.POSITION_CONTROL,
        targetPosition=1.0,
        positionGain=0.5,
        velocityGain=0.1,
        force=23.7,
    )
    p.stepSimulation()
    if i % 100 == 0:
        q, dq, _, _ = p.getJointState(robot, target_id)
        print(f"  шаг {i:4d}: q={q:+.4f}, dq={dq:+.4f}")

q_final, _, _, _ = p.getJointState(robot, target_id)
print(f"  q_final = {q_final:+.4f}")
print(f"  {'✅ СУСТАВ ДВИГАЕТСЯ' if abs(q_final - 0.0) > 0.01 else '❌ СУСТАВ НЕ ДВИГАЕТСЯ'}")

# --- Тест 3: смена dynamics ---
print("\n=== ТЕСТ 3: changeDynamics (damping=0, friction=0) + TORQUE_CONTROL ===")
p.resetJointState(robot, target_id, 0.0, 0.0)
p.changeDynamics(robot, target_id, jointDamping=0.0, jointFriction=0.0, linearDamping=0.0, angularDamping=0.0)
q0, _, _, _ = p.getJointState(robot, target_id)

for i in range(1000):
    p.setJointMotorControl2(
        robot, target_id,
        controlMode=p.VELOCITY_CONTROL,
        force=0,
    )
    p.setJointMotorControl2(
        robot, target_id,
        controlMode=p.TORQUE_CONTROL,
        force=5.0,
    )
    p.stepSimulation()
    if i % 100 == 0:
        q, dq, _, _ = p.getJointState(robot, target_id)
        print(f"  шаг {i:4d}: q={q:+.4f}, dq={dq:+.4f}")

q_final, _, _, _ = p.getJointState(robot, target_id)
print(f"  q_final = {q_final:+.4f}, дельта = {q_final - q0:+.4f}")
print(f"  {'✅ СУСТАВ ДВИГАЕТСЯ' if abs(q_final - q0) > 0.01 else '❌ СУСТАВ НЕ ДВИГАЕТСЯ'}")

print("\n=== ДИАГНОСТИКА ЗАВЕРШЕНА ===")
print("Смотрите вывод выше: в каком тесте сустав сдвинулся — та и есть рабочая конфигурация.")

# Держим окно открытым
while p.isConnected():
    p.stepSimulation()
    time.sleep(1/240)