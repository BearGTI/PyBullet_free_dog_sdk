# PyBullet_free_dog_sdk
Simulator for free dog sdk


# PyBullet_free_dog_sdk

**Unitree Go1 PyBullet Simulator (Gazebo Physics + `free-dog-sdk` Bridge)**

A lightweight, cross-platform PyBullet physics simulator for the **Unitree Go1** quadruped robot. It replicates the physics parameters, contact dynamics, and 1000 Hz simulation step from the official **Unitree ROS / Gazebo** stack while speaking the exact 807-byte binary `lowCmd` / `lowState` protocol of **`free-dog-sdk`** — allowing you to test gaits, balance controllers, and dances on Windows, Linux, or macOS without installing ROS or Ubuntu.

---

## Key Features
* **Gazebo-Accurate Physics:** 1000 Hz physics loop, foot friction (`mu = 0.6`), body friction (`mu = 0.2`), contact stiffness (`1e6`), local foot contact force sensors (`foot_contact_plugin`), and 3D ground reaction force vectors (`draw_force_plugin`).
* **Native `free-dog-sdk` Compatibility:** Drop-in replacement for UDP communication (`PyBulletConnection`), supporting `lowCmd` and `lowState` byte packets out of the box.
* **Real-Time Physics Control Panel:** Live GUI window to adjust gravity, surface/foot friction, payload mass, restitution, apply external pushes, spawn obstacles, and test presets (*Ice*, *Moon*, *Air Hang*).
* **Joint & Axis Visualizer:** Interactive window with per-leg checkboxes to display live `(X, Y, Z)` coordinates, joint spheres, and local 3D coordinate axes on the trunk and every leg joint.
* **Included Motion Demos:** Trot gait (`run_trot_demo.py`), Waltz dance (`run_waltz_demo.py`), Boston Dynamics-style Fouetté with IMU balance (`run_fouette_demo.py`), and Sitting pose (`run_sit_demo.py`).

---

## Credits & Upstream Sources
This project builds upon two open-source repositories:
1. **[`free-dog-sdk`](https://github.com/Bin4ry/free-dog-sdk)** — Python implementation of the Unitree binary UDP communication protocol (`ucl`).
2. **[`unitree_ros`](https://github.com/unitreerobotics/unitree_ros)** — Official URDF descriptions, Gazebo physics parameters, and 3D `.dae` meshes for Unitree robots.

---

## Installation & Setup

### 1. Clone `free-dog-sdk`
Clone or download the [`free-dog-sdk`](https://github.com/Bin4ry/free-dog-sdk) repository to your machine:
```bash
git clone https://github.com
cd free-dog-sdk
```

### 2. Add the `sim` Folder
Place the **`sim`** folder from this repository directly into the **root directory of `free-dog-sdk`**.

### 3. Download Go1 3D Meshes from `unitree_ros`
> **Note:** Due to file size limits on GitHub, the 3D `.dae` mesh files could not be uploaded to this repository and must be copied from the official [`unitree_ros`](https://github.com/unitreerobotics/unitree_ros) repository.

1. Clone or download [`unitree_ros`](https://github.com/unitreerobotics/unitree_ros):
   ```bash
   git clone https://github.com
   ```
2. Navigate to `unitree_ros/robots/go1_description/meshes/`.
3. Copy all `.dae` mesh files (`trunk.dae`, `hip.dae`, `thigh.dae`, `thigh_mirror.dae`, `calf.dae`, `depthCamera.dae`, `ultraSound.dae`) into your **`free-dog-sdk/sim/`** folder.

Your final directory structure should look like this:
```text
free-dog-sdk/
├── ucl/                          # From Bin4ry/free-dog-sdk
├── example_position(lowlevel).py # From Bin4ry/free-dog-sdk
├── example_walk(highlevel).py    # From Bin4ry/free-dog-sdk
└── sim/                          # Placed in the root of free-dog-sdk
    ├── pybullet_connection.py
    ├── leg_visualizer.py
    ├── obstacles.py
    ├── go1.urdf
    ├── trunk.dae                 # Copied from unitree_ros
    ├── hip.dae                   # Copied from unitree_ros
    ├── thigh.dae                 # Copied from unitree_ros
    ├── thigh_mirror.dae          # Copied from unitree_ros
    ├── calf.dae                  # Copied from unitree_ros
    ├── depthCamera.dae           # Copied from unitree_ros
    ├── ultraSound.dae            # Copied from unitree_ros
    ├── run_trot_demo.py
    ├── run_waltz_demo.py
    ├── run_fouette_demo.py
    └── run_sit_demo.py
```

### 4. Install Python Dependencies
Make sure you have Python 3.9–3.12 installed (with `tkinter` enabled), then install the required packages:
```bash
pip install -r requirements.txt
pip install numpy pybullet
```

---

## Usage

Navigate to the `sim` directory and run any demo script:

```bash
cd sim

# Run the trot gait with real-time physics & joint visualizer windows
python run_trot_demo.py

# Other included demos:
python run_waltz_demo.py     # 3/4 Waltz dance
python run_fouette_demo.py   # Single-leg balance & fouetté turn with IMU stabilization
python run_sit_demo.py       # Smooth sitting transition
```

### Customizing Default Gazebo Physics
You can edit the default physics parameters at the top of `sim/pybullet_connection.py` inside the `GAZEBO_PHYSICS_DEFAULTS` dictionary:
```python
GAZEBO_PHYSICS_DEFAULTS = {
    "gravity_z": -9.81,
    "spawn_z": 0.34,
    "spawn_stand_pose": True,
    "foot_friction": 0.6,
    "body_friction": 0.2,
    "plane_friction": 1.0,
}
```

