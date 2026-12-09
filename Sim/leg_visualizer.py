import threading
import tkinter as tk
from tkinter import ttk
import pybullet as p

LEG_DEFS = {
    "BASE": {
        "label": "Trunk / IMU (Центр корпуса)",
        "color": [0.9, 0.2, 0.9, 0.95],
        "links": [
            ("Trunk (Центр)", "trunk"),
        ],
    },
    "FR": {
        "label": "FR (Передняя правая)",
        "color": [1.0, 0.2, 0.2, 0.95],
        "links": [
            ("Hip (Отведение)", "FR_hip"),
            ("Thigh (Таз/Бедро)", "FR_thigh"),
            ("Calf (Колено)", "FR_calf"),
            ("Foot (Стопа)", "FR_foot"),
        ],
    },
    "FL": {
        "label": "FL (Передняя левая)",
        "color": [0.2, 0.85, 0.2, 0.95],
        "links": [
            ("Hip (Отведение)", "FL_hip"),
            ("Thigh (Таз/Бедро)", "FL_thigh"),
            ("Calf (Колено)", "FL_calf"),
            ("Foot (Стопа)", "FL_foot"),
        ],
    },
    "RR": {
        "label": "RR (Задняя правая)",
        "color": [0.2, 0.5, 1.0, 0.95],
        "links": [
            ("Hip (Отведение)", "RR_hip"),
            ("Thigh (Таз/Бедро)", "RR_thigh"),
            ("Calf (Колено)", "RR_calf"),
            ("Foot (Стопа)", "RR_foot"),
        ],
    },
    "RL": {
        "label": "RL (Задняя левая)",
        "color": [1.0, 0.75, 0.1, 0.95],
        "links": [
            ("Hip (Отведение)", "RL_hip"),
            ("Thigh (Таз/Бедро)", "RL_thigh"),
            ("Calf (Колено)", "RL_calf"),
            ("Foot (Стопа)", "RL_foot"),
        ],
    },
}


class LegJointVisualizer:
    def __init__(self, conn):
        self.conn = conn
        self._lock = threading.Lock()
        self.enabled_legs = {k: False for k in LEG_DEFS}
        self._dot_bodies = {}
        self._axis_lines = {}
        self._hidden_dots = set()
        self._latest_coords = {}
        self._frame_counter = 0

        self.win = None
        self.vars = {}
        self.leg_frames = {}
        self.coord_labels = {}

        if getattr(conn, "_ctrl_win", None) is not None and conn._ctrl_win.root is not None:
            conn._ctrl_win.root.after(0, self._build_ui, conn._ctrl_win.root, True)
        else:
            threading.Thread(target=self._run_standalone_tk, daemon=True).start()

    def _run_standalone_tk(self):
        root = tk.Tk()
        self._build_ui(root, is_toplevel=False)
        root.mainloop()

    def _build_ui(self, parent, is_toplevel: bool):
        self.win = tk.Toplevel(parent) if is_toplevel else parent
        self.win.title("Координаты XYZ и оси суставов")
        self.win.geometry("440x680+460+50")
        self.win.attributes("-topmost", True)

        main_frame = ttk.Frame(self.win, padding=12)
        main_frame.pack(fill=tk.BOTH, expand=True)

        ttk.Label(
            main_frame,
            text="Выберите узлы (точки, оси XYZ и координаты)",
            font=("Segoe UI", 10, "bold"),
        ).pack(pady=(0, 8))

        chk_bar = ttk.Frame(main_frame)
        chk_bar.pack(fill=tk.X, pady=(0, 8))

        for leg_key, info in LEG_DEFS.items():
            var = tk.BooleanVar(value=False)
            self.vars[leg_key] = var
            cb = ttk.Checkbutton(
                chk_bar,
                text=info["label"],
                variable=var,
                command=lambda k=leg_key: self._on_toggle(k),
            )
            cb.pack(anchor="w", pady=2)

            lf = ttk.LabelFrame(main_frame, text=f"Координаты: {info['label']}", padding=8)
            self.leg_frames[leg_key] = lf
            self.coord_labels[leg_key] = {}

            for part_label, _ in info["links"]:
                lbl = ttk.Label(
                    lf,
                    text=f"{part_label:<18}:  X = 0.000   Y = 0.000   Z = 0.000",
                    font=("Consolas", 9),
                )
                lbl.pack(anchor="w", pady=1)
                self.coord_labels[leg_key][part_label] = lbl

        self._refresh_ui()

    def _on_toggle(self, leg_key: str):
        state = bool(self.vars[leg_key].get())
        with self._lock:
            self.enabled_legs[leg_key] = state
            self._frame_counter = 0

        if state:
            self.leg_frames[leg_key].pack(fill=tk.X, pady=4)
        else:
            self.leg_frames[leg_key].pack_forget()

    def _refresh_ui(self):
        if self.win is None:
            return
        with self._lock:
            coords_snapshot = {k: list(v) for k, v in self._latest_coords.items()}
            enabled_snapshot = self.enabled_legs.copy()

        for leg_key, is_on in enabled_snapshot.items():
            if is_on and leg_key in coords_snapshot:
                for part_label, (x, y, z) in coords_snapshot[leg_key]:
                    lbl = self.coord_labels[leg_key].get(part_label)
                    if lbl:
                        lbl.config(text=f"{part_label:<18}:  X ={x:+.3f}  Y ={y:+.3f}  Z ={z:+.3f}")

        self.win.after(60, self._refresh_ui)

    def update(self):
        if not p.isConnected(self.conn.client):
            return

        self._frame_counter += 1
        if (self._frame_counter % 16) != 1:
            return

        with self._lock:
            enabled_snapshot = self.enabled_legs.copy()

        has_visible = any(enabled_snapshot.values())
        has_to_hide = any(k not in self._hidden_dots for k in self._dot_bodies)
        if not has_visible and not has_to_hide:
            return

        new_coords = {}
        for leg_key, info in LEG_DEFS.items():
            is_on = enabled_snapshot[leg_key]
            leg_points = []

            for part_label, link_name in info["links"]:
                dot_key = (leg_key, link_name)
                if not is_on:
                    if dot_key in self._dot_bodies and dot_key not in self._hidden_dots:
                        p.resetBasePositionAndOrientation(
                            self._dot_bodies[dot_key], [0, 0, -10], [0, 0, 0, 1]
                        )
                        if dot_key in self._axis_lines:
                            for line_id in self._axis_lines[dot_key]:
                                p.addUserDebugLine(
                                    [0, 0, -10], [0, 0, -10], [0, 0, 0],
                                    lineWidth=1, replaceItemUniqueId=line_id
                                )
                        self._hidden_dots.add(dot_key)
                    continue

                self._hidden_dots.discard(dot_key)
                lid = self.conn.link_name_to_id.get(link_name)
                if lid is None:
                    continue

                if lid == -1:
                    pos, orn = p.getBasePositionAndOrientation(self.conn.robot)
                else:
                    link_state = p.getLinkState(self.conn.robot, lid)
                    pos, orn = link_state[4], link_state[5]

                leg_points.append((part_label, pos))

                if dot_key not in self._dot_bodies:
                    vis = p.createVisualShape(
                        p.GEOM_SPHERE, radius=0.022, rgbaColor=info["color"]
                    )
                    bid = p.createMultiBody(
                        baseMass=0,
                        baseVisualShapeIndex=vis,
                        basePosition=pos,
                    )
                    self._dot_bodies[dot_key] = bid
                else:
                    p.resetBasePositionAndOrientation(
                        self._dot_bodies[dot_key], pos, [0, 0, 0, 1]
                    )

                axis_len = 0.09 if lid == -1 else 0.065
                px, _ = p.multiplyTransforms(pos, orn, [axis_len, 0, 0], [0, 0, 0, 1])
                py, _ = p.multiplyTransforms(pos, orn, [0, axis_len, 0], [0, 0, 0, 1])
                pz, _ = p.multiplyTransforms(pos, orn, [0, 0, axis_len], [0, 0, 0, 1])

                if dot_key not in self._axis_lines:
                    lx = p.addUserDebugLine(pos, px, [1, 0, 0], lineWidth=2.5)
                    ly = p.addUserDebugLine(pos, py, [0, 1, 0], lineWidth=2.5)
                    lz = p.addUserDebugLine(pos, pz, [0, 0.4, 1], lineWidth=2.5)
                    self._axis_lines[dot_key] = (lx, ly, lz)
                else:
                    lx, ly, lz = self._axis_lines[dot_key]
                    p.addUserDebugLine(pos, px, [1, 0, 0], lineWidth=2.5, replaceItemUniqueId=lx)
                    p.addUserDebugLine(pos, py, [0, 1, 0], lineWidth=2.5, replaceItemUniqueId=ly)
                    p.addUserDebugLine(pos, pz, [0, 0.4, 1], lineWidth=2.5, replaceItemUniqueId=lz)

            if is_on:
                new_coords[leg_key] = leg_points

        with self._lock:
            self._latest_coords = new_coords
