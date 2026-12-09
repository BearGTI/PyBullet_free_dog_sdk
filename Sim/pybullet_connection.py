import os
import time
import threading
import tkinter as tk
from tkinter import ttk
import numpy as np
import pybullet as p
import pybullet_data
from leg_visualizer import LegJointVisualizer

from ucl.common import float_to_hex
from ucl.enums import MotorModeLow
from ucl.complex import motorCmdArray
from ucl.lowCmd import lowCmd

# ==============================================================================
# ДЕФОЛТНЫЕ НАСТРОЙКИ ФИЗИКИ ИЗ GAZEBO (можно редактировать прямо здесь)
# ==============================================================================
GAZEBO_PHYSICS_DEFAULTS = {
    "gravity_z": -9.81,          # Гравитация (м/с^2) — wname="earth" из normal.launch
    "spawn_z": 0.34,             # Высота спавна над полом (0.6 как в Gazebo или 0.34 для стойки)
    "spawn_stand_pose": True,    # True = сразу стойка, False = суставы в 0 при спавне
    "time_step": 1.0 / 1000.0,   # Шаг симуляции (1000 Гц как в Gazebo)
    "substeps": 2,               # Подшагов на 1 пакет (2 * 1мс = 2мс = 500 Гц)
    "foot_friction": 0.6,        # Трение стоп (mu1=0.6, mu2=0.6 из go1.urdf)
    "body_friction": 0.2,        # Трение корпуса и ног (mu1=0.2 из go1.urdf)
    "plane_friction": 1.0,       # Трение поверхности пола
    "contact_stiffness": 1e6,    # Жёсткость контакта (kp=1000000 из go1.urdf)
    "contact_damping": 1.0,      # Демпфирование контакта (kd=1.0 из go1.urdf)
    "restitution": 0.0,          # Упругость/отскок (0.0 = без отскока)
    "payload_mass": 0.0,         # Дополнительный груз на спину робота (кг)
    "fixed_base": False,         # False = свободно стоит/падает, True = подвес
    "draw_forces": True,         # Рисовать векторы силы (draw_force_plugin.cc, масштаб F/20)
}

JOINT_NAMES = [
    'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
    'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
    'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
    'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
]
JOINT_KEYS = [
    'FR_0', 'FR_1', 'FR_2', 'FL_0', 'FL_1', 'FL_2',
    'RR_0', 'RR_1', 'RR_2', 'RL_0', 'RL_1', 'RL_2',
]
FOOT_LINK_NAMES = ['FR_foot', 'FL_foot', 'RR_foot', 'RL_foot']

STAND_Q = {
    'FR_hip_joint': 0.0, 'FR_thigh_joint': 0.8, 'FR_calf_joint': -1.6,
    'FL_hip_joint': 0.0, 'FL_thigh_joint': 0.8, 'FL_calf_joint': -1.6,
    'RR_hip_joint': 0.0, 'RR_thigh_joint': 0.8, 'RR_calf_joint': -1.6,
    'RL_hip_joint': 0.0, 'RL_thigh_joint': 0.8, 'RL_calf_joint': -1.6,
}
class PhysicsControlWindow:
    """Отдельное GUI-окно для изменения физики PyBullet в реальном времени."""

    def __init__(self, conn):
        self.conn = conn
        self.root = None
        self.vars = {}
        self.thread = threading.Thread(target=self._run_tk, daemon=True)
        self.thread.start()

    def _run_tk(self):
        self.root = tk.Tk()
        self.root.title("Управление физикой симулятора (Gazebo / PyBullet)")
        self.root.geometry("430x540+20+50")
        self.root.attributes("-topmost", True)

        main_frame = ttk.Frame(self.root, padding=12)
        main_frame.pack(fill=tk.BOTH, expand=True)

        ttk.Label(
            main_frame,
            text="Параметры физики (меняются в реальном времени)",
            font=("Segoe UI", 10, "bold")
        ).pack(pady=(0, 10))

        sliders = [
            ("gravity_z", "Гравитация Z (м/с²)", -20.0, 0.0, 0.1),
            ("foot_friction", "Трение стоп (mu)", 0.05, 2.0, 0.05),
            ("plane_friction", "Трение пола (mu)", 0.05, 2.0, 0.05),
            ("body_friction", "Трение корпуса/ног", 0.05, 1.5, 0.05),
            ("payload_mass", "Груз на спину (кг)", 0.0, 10.0, 0.2),
            ("restitution", "Отскок (restitution)", 0.0, 0.9, 0.05),
        ]

        for key, label, vmin, vmax, res in sliders:
            row = ttk.Frame(main_frame)
            row.pack(fill=tk.X, pady=4)

            val_var = tk.DoubleVar(value=self.conn.phys[key])
            self.vars[key] = val_var

            header = ttk.Frame(row)
            header.pack(fill=tk.X)
            ttk.Label(header, text=label).pack(side=tk.LEFT)
            val_lbl = ttk.Label(header, text=f"{val_var.get():.2f}", width=7, anchor="e")
            val_lbl.pack(side=tk.RIGHT)

            def make_cb(k, v_var, l_widget, step):
                def on_slide(val):
                    rounded = round(float(val) / step) * step
                    v_var.set(rounded)
                    l_widget.config(text=f"{rounded:.2f}")
                    self.conn.update_physics_param(k, rounded)
                return on_slide

            scale = ttk.Scale(
                row, from_=vmin, to=vmax, variable=val_var, orient=tk.HORIZONTAL,
                command=make_cb(key, val_var, val_lbl, res)
            )
            scale.pack(fill=tk.X)

        chk_frame = ttk.Frame(main_frame)
        chk_frame.pack(fill=tk.X, pady=8)

        self.vars["draw_forces"] = tk.BooleanVar(value=self.conn.phys["draw_forces"])
        ttk.Checkbutton(
            chk_frame,
            text="Показывать векторы сил на стопах (draw_force_plugin)",
            variable=self.vars["draw_forces"],
            command=lambda: self.conn.update_physics_param("draw_forces", self.vars["draw_forces"].get())
        ).pack(anchor="w")

        self.vars["hang_in_air"] = tk.BooleanVar(value=self.conn.phys["fixed_base"])
        ttk.Checkbutton(
            chk_frame,
            text="Подвесить корпус в воздухе (виртуальный трос)",
            variable=self.vars["hang_in_air"],
            command=lambda: self.conn.toggle_air_hang(self.vars["hang_in_air"].get())
        ).pack(anchor="w", pady=(4, 0))

        btn_frame = ttk.LabelFrame(main_frame, text="Тест устойчивости и пресеты", padding=8)
        btn_frame.pack(fill=tk.X, pady=10)

        push_row = ttk.Frame(btn_frame)
        push_row.pack(fill=tk.X, pady=3)
        ttk.Button(push_row, text="Толкнуть вбок (Y)", command=lambda: self.conn.queue_push([0, 180, 0])).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(push_row, text="Толкнуть вперёд (X)", command=lambda: self.conn.queue_push([180, 0, 0])).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        preset_row = ttk.Frame(btn_frame)
        preset_row.pack(fill=tk.X, pady=3)
        ttk.Button(preset_row, text="Лёд (mu=0.08)", command=self._preset_ice).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(preset_row, text="Луна (g=-1.62)", command=self._preset_moon).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)
        ttk.Button(preset_row, text="Сброс в Gazebo", command=self._reset_gazebo).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2)

        self.root.mainloop()

    def _preset_ice(self):
        self._set_slider("foot_friction", 0.08)
        self._set_slider("plane_friction", 0.08)

    def _preset_moon(self):
        self._set_slider("gravity_z", -1.62)

    def _reset_gazebo(self):
        for k in ["gravity_z", "foot_friction", "plane_friction", "body_friction", "payload_mass", "restitution"]:
            self._set_slider(k, GAZEBO_PHYSICS_DEFAULTS[k])
        self.vars["draw_forces"].set(GAZEBO_PHYSICS_DEFAULTS["draw_forces"])
        self.conn.update_physics_param("draw_forces", GAZEBO_PHYSICS_DEFAULTS["draw_forces"])
        if not GAZEBO_PHYSICS_DEFAULTS["fixed_base"] and self.vars["hang_in_air"].get():
            self.vars["hang_in_air"].set(False)
            self.conn.toggle_air_hang(False)

    def _set_slider(self, key, val):
        if key in self.vars:
            self.vars[key].set(val)
            self.conn.update_physics_param(key, val)
class PyBulletConnection:
    def __init__(
        self,
        urdf_path: str,
        gui: bool = True,
        physics_window: bool = True,
        **overrides,
    ):
        self.urdf_path = urdf_path
        self.phys = GAZEBO_PHYSICS_DEFAULTS.copy()
        self.phys.update(overrides)

        self.time_step = self.phys["time_step"]
        self.substeps = self.phys["substeps"]
        self.fixed_base = self.phys["fixed_base"]
        self.draw_forces = self.phys["draw_forces"] and gui

        self._lock = threading.Lock()
        self._pending_updates = {}
        self._pending_push = None
        self._hang_constraint = None
        self._want_hang = self.fixed_base
        self._force_line_ids = [-1, -1, -1, -1]
        self._contact_draw_tick = 0

        if gui:
            self.client = p.connect(p.GUI)
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
        else:
            self.client = p.connect(p.DIRECT)

        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setAdditionalSearchPath(os.path.dirname(os.path.abspath(urdf_path)))

        p.setPhysicsEngineParameter(
            fixedTimeStep=self.time_step,
            numSolverIterations=50,
            erp=0.2,
            contactERP=0.2,
            frictionERP=0.2,
        )
        p.setTimeStep(self.time_step)

        plane_shape = p.createCollisionShape(p.GEOM_PLANE)
        self.plane = p.createMultiBody(baseMass=0, baseCollisionShapeIndex=plane_shape)

        start_z = float(self.phys["spawn_z"])
        flags = p.URDF_USE_SELF_COLLISION | p.URDF_USE_INERTIA_FROM_FILE
        self.robot = p.loadURDF(
            os.path.abspath(urdf_path),
            basePosition=[0, 0, start_z],
            baseOrientation=p.getQuaternionFromEuler([0, 0, 0]),
            flags=flags,
            useFixedBase=self.fixed_base,
        )

        self.base_mass = p.getDynamicsInfo(self.robot, -1)[0]

        self.joint_ids = {}
        self.link_name_to_id = {'base': -1}
        for i in range(p.getNumJoints(self.robot)):
            info = p.getJointInfo(self.robot, i)
            j_name = info[1].decode('utf-8')
            l_name = info[12].decode('utf-8')
            self.link_name_to_id[l_name] = i
            if j_name in JOINT_NAMES:
                self.joint_ids[j_name] = i

        self.foot_link_ids = [self.link_name_to_id[name] for name in FOOT_LINK_NAMES]
        self.foot_forces_local = [np.zeros(3) for _ in range(4)]
        self.foot_forces_z = [0.0, 0.0, 0.0, 0.0]

        self._apply_all_physics()

        self.joint_limits = {}
        self.joint_effort = {}
        for name, jid in self.joint_ids.items():
            info = p.getJointInfo(self.robot, jid)
            self.joint_limits[name] = (info[8], info[9])
            self.joint_effort[name] = info[10]
            init_q = STAND_Q[name] if (self.phys["spawn_stand_pose"] and not self.fixed_base) else 0.0
            p.resetJointState(self.robot, jid, init_q, 0.0)
            p.setJointMotorControl2(self.robot, jid, p.VELOCITY_CONTROL, force=0)

        for foot_name in FOOT_LINK_NAMES:
            calf_name = foot_name.replace('_foot', '_calf')
            p.setCollisionFilterPair(
                self.robot, self.robot,
                self.link_name_to_id[calf_name],
                self.link_name_to_id[foot_name],
                enableCollision=0,
            )

        for _ in range(10):
            p.stepSimulation()

        self.data = []
        self._running = False
        self._ctrl_win = PhysicsControlWindow(self) if (gui and physics_window) else None
        self.leg_viz = None

        mode_str = f"подвес z={start_z} м" if self.fixed_base else f"Gazebo spawn z={start_z} м (1000Hz)"
        print(f"[PyBulletConnection] Загружено {len(self.joint_ids)} суставов ({mode_str})")

    def open_leg_visualizer(self):
        """Открывает окно с галочками для 4 лап, точками и осями XYZ на суставах."""
        if self._ctrl_win is not None:
            for _ in range(50):
                if self._ctrl_win.root is not None:
                    break
                time.sleep(0.01)
        if self.leg_viz is None:
            self.leg_viz = LegJointVisualizer(self)
        return self.leg_viz

    def update_physics_param(self, key: str, value):
        with self._lock:
            self.phys[key] = value
            self._pending_updates[key] = value

    def queue_push(self, force_xyz):
        with self._lock:
            self._pending_push = list(force_xyz)

    def toggle_air_hang(self, hang: bool):
        with self._lock:
            self._want_hang = hang

    def _apply_all_physics(self):
        p.setGravity(0, 0, self.phys["gravity_z"])
        p.changeDynamics(
            self.plane, -1,
            lateralFriction=self.phys["plane_friction"],
            restitution=self.phys["restitution"],
        )
        p.changeDynamics(
            self.robot, -1,
            mass=self.base_mass + self.phys["payload_mass"],
            lateralFriction=self.phys["body_friction"],
            restitution=self.phys["restitution"],
            contactStiffness=self.phys["contact_stiffness"],
            contactDamping=self.phys["contact_damping"],
            linearDamping=0.0,
            angularDamping=0.0,
        )
        for l_name, lid in self.link_name_to_id.items():
            if lid == -1:
                continue
            fric = self.phys["foot_friction"] if l_name in FOOT_LINK_NAMES else self.phys["body_friction"]
            p.changeDynamics(
                self.robot, lid,
                lateralFriction=fric,
                spinningFriction=0.01 if l_name in FOOT_LINK_NAMES else 0.0,
                rollingFriction=0.01 if l_name in FOOT_LINK_NAMES else 0.0,
                restitution=self.phys["restitution"],
                contactStiffness=self.phys["contact_stiffness"],
                contactDamping=self.phys["contact_damping"],
            )

    def _process_pending_physics(self):
        with self._lock:
            updates = self._pending_updates.copy()
            self._pending_updates.clear()
            push = self._pending_push
            self._pending_push = None
            want_hang = self._want_hang

        if updates:
            self.draw_forces = bool(self.phys["draw_forces"])
            if not self.draw_forces:
                for i, line_id in enumerate(self._force_line_ids):
                    if line_id >= 0:
                        p.addUserDebugLine(
                            [0, 0, -10], [0, 0, -10], lineColorRGB=[0, 1, 0],
                            lineWidth=1, replaceItemUniqueId=line_id
                        )
            else:
                self._contact_draw_tick = 0
            self._apply_all_physics()

        if push is not None:
            p.applyExternalForce(
                self.robot, -1,
                forceObj=push,
                posObj=[0, 0, 0],
                flags=p.LINK_FRAME,
            )

        if not self.fixed_base:
            if want_hang and self._hang_constraint is None:
                pos, _ = p.getBasePositionAndOrientation(self.robot)
                self._hang_constraint = p.createConstraint(
                    self.robot, -1, -1, -1,
                    p.JOINT_FIXED, [0, 0, 0], [0, 0, 0],
                    [pos[0], pos[1], max(pos[2] + 0.15, 0.55)]
                )
            elif not want_hang and self._hang_constraint is not None:
                p.removeConstraint(self._hang_constraint)
                self._hang_constraint = None
    def startRecv(self):
        self._running = True

    def stopRecv(self):
        self._running = False

    def getData(self):
        ret = self.data.copy()
        self.data.clear()
        return ret

    def send(self, cmd_bytes):
        if not p.isConnected(self.client):
            return

        self._process_pending_physics()
        cmd = self._parse_low_cmd(cmd_bytes)

        for _ in range(self.substeps):
            for key, name in zip(JOINT_KEYS, JOINT_NAMES):
                motor = getattr(cmd.motorCmd, key)
                self._apply_motor_cmd(name, motor)
            p.stepSimulation()

        self._update_foot_contacts()
        if self.leg_viz is not None:
            self.leg_viz.update()
        self.data.append(self._build_low_state_bytes())

    def _update_foot_contacts(self):
        """Точная копия foot_contact_plugin.cc + draw_force_plugin.cc с делителем FPS."""
        self._contact_draw_tick += 1
        should_draw = self.draw_forces and ((self._contact_draw_tick % 16) == 1)

        for idx, lid in enumerate(self.foot_link_ids):
            contacts = p.getContactPoints(bodyA=self.robot, linkIndexA=lid)
            total_force_world = np.zeros(3)
            count = len(contacts)

            for c in contacts:
                f_vec = c[9] * np.array(c[7])
                if len(c) >= 14:
                    f_vec += c[10] * np.array(c[11]) + c[12] * np.array(c[13])
                total_force_world += f_vec

            link_state = p.getLinkState(self.robot, lid)
            foot_pos = link_state[0]
            foot_orn = link_state[1]

            if count > 0:
                avg_force_world = total_force_world / float(count)
                inv_pos, inv_orn = p.invertTransform([0, 0, 0], foot_orn)
                local_f, _ = p.multiplyTransforms([0, 0, 0], inv_orn, avg_force_world.tolist(), [0, 0, 0, 1])
                self.foot_forces_local[idx] = np.array(local_f)
                self.foot_forces_z[idx] = float(np.linalg.norm(local_f))
            else:
                self.foot_forces_local[idx] = np.zeros(3)
                self.foot_forces_z[idx] = 0.0

            if should_draw:
                local_end = (self.foot_forces_local[idx] / 20.0).tolist()
                world_end, _ = p.multiplyTransforms(foot_pos, foot_orn, local_end, [0, 0, 0, 1])
                if self._force_line_ids[idx] < 0:
                    self._force_line_ids[idx] = p.addUserDebugLine(
                        foot_pos, world_end, lineColorRGB=[0, 1, 0], lineWidth=3
                    )
                else:
                    p.addUserDebugLine(
                        foot_pos, world_end, lineColorRGB=[0, 1, 0], lineWidth=3,
                        replaceItemUniqueId=self._force_line_ids[idx]
                    )

    def _parse_low_cmd(self, data: bytes) -> lowCmd:
        cmd = lowCmd()
        cmd.head = data[0:2]
        cmd.levelFlag = data[2]
        cmd.frameReserve = data[3]
        cmd.SN = data[4:12]
        cmd.version = data[12:20]
        cmd.bandWidth = data[20:22]
        cmd.motorCmd = motorCmdArray().fromBytes(data[22:562])
        return cmd

    def _apply_motor_cmd(self, joint_name: str, motor):
        jid = self.joint_ids[joint_name]
        q_cmd = motor.q if motor.q != 1e9 else None
        dq_cmd = motor.dq if abs(motor.dq) < 16000.0 else 0.0
        Kp = float(motor.Kp) if motor.Kp else 0.0
        Kd = float(motor.Kd) if motor.Kd else 0.0
        tau = float(motor.tau) if motor.tau else 0.0

        q_cur, dq_cur, _, _ = p.getJointState(self.robot, jid)
        if q_cmd is not None and Kp > 0:
            tau += Kp * (q_cmd - q_cur)
        if Kd > 0:
            tau += Kd * (dq_cmd - dq_cur)

        max_effort = self.joint_effort[joint_name]
        tau = max(-max_effort, min(max_effort, tau))

        lower, upper = self.joint_limits[joint_name]
        if (q_cur <= lower and tau < 0) or (q_cur >= upper and tau > 0):
            tau = 0.0

        p.setJointMotorControl2(self.robot, jid, p.VELOCITY_CONTROL, force=0)
        p.setJointMotorControl2(self.robot, jid, p.TORQUE_CONTROL, force=tau)

    def _build_low_state_bytes(self) -> bytes:
        buf = bytearray(807)
        buf[0:2] = bytes.fromhex('FEEF')
        buf[2] = 0xff
        buf[22:75] = self._pack_imu()

        for i in range(20):
            off = 75 + i * 32
            if i < 12:
                jid = self.joint_ids[JOINT_NAMES[i]]
                q, dq, _, tau = p.getJointState(self.robot, jid)
                mode = MotorModeLow.Servo.value
            else:
                q, dq, tau, mode = 0.0, 0.0, 0.0, 0
            buf[off:off + 32] = self._pack_motor_state(mode, q, dq, tau)

        buf[715:739] = self._pack_bms()
        foot_bytes = bytearray(8)
        for i in range(4):
            val = int(max(-32768, min(32767, round(self.foot_forces_z[i]))))
            foot_bytes[i * 2:(i + 1) * 2] = val.to_bytes(2, 'little', signed=True)
        buf[739:747] = foot_bytes
        buf[747:755] = foot_bytes
        return bytes(buf)

    def _pack_imu(self) -> bytes:
        pos, orn = p.getBasePositionAndOrientation(self.robot)
        lin, ang = p.getBaseVelocity(self.robot)
        rpy = p.getEulerFromQuaternion(orn)
        out = bytearray()
        for v in (*orn, *ang, *lin, *rpy):
            out += float_to_hex(v)
        out += bytes([30, 0])
        return bytes(out)

    def _pack_motor_state(self, mode, q, dq, tau) -> bytes:
        out = bytearray(32)
        out[0] = mode
        out[1:5] = float_to_hex(q)
        out[5:9] = float_to_hex(dq)
        tau_int = max(-32768, min(32767, int(round(tau / 0.00390625))))
        out[11:13] = tau_int.to_bytes(2, 'little', signed=True)
        out[13:17] = float_to_hex(q)
        out[17:21] = float_to_hex(dq)
        out[24] = 30
        return bytes(out)

    def _pack_bms(self) -> bytes:
        out = bytearray(24)
        out[3] = 100
        out[10] = out[11] = 25
        out[12] = out[13] = 30
        out[14:24] = bytes([131] * 10)
        return bytes(out)

    def close(self):
        if p.isConnected(self.client):
            p.disconnect(self.client)
