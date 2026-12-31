# Cooperative Robotics — Course Assignments

This repository contains the assignment implementations for the Master's degree course in **Cooperative Robotics**.

The repository is structured into two main assignments:
- **Assignment 1:** Kinematic Task-Priority Inverse Kinematics (TPIK) for Underwater Vehicle-Manipulator Systems (UVMS).
- **Assignment 2:** Bi-manual cooperative manipulation using two Franka Emika Panda arms.

---

## Assignment 1: UVMS Task-Priority Kinematic Control

This assignment focuses on the Kinematic Control Layer (KCL) of a 13-DOF Underwater Vehicle-Manipulator System (UVMS) consisting of a 6-DOF floating base and a 7-DOF ROBUST manipulator arm. The overall system velocity vector is defined as:

$$\dot{\boldsymbol{y}} = \begin{bmatrix} \dot{\boldsymbol{q}} \\ {}^v\boldsymbol{v} \\ {}^v\boldsymbol{\omega} \end{bmatrix} \in \mathbb{R}^{13}$$

Tasks are derived using the 8-step task design methodology and resolved hierarchically using the saturated Inverse Kinematics Control Architecture Task (iCAT) solver.

### Implemented Tasks & Exercises

#### 1. Exercise 1: Vehicle Position Control Task (`TaskVehiclePosition.m`)
- **Objective:** Drive the 3D position origin $O_v$ of the vehicle to a target position in world frame:
  $$\boldsymbol{w\_vehicle\_goal\_position} = [10.5, 37.5, -38]^T \text{ m}$$
- **Initial Pose:** $\boldsymbol{\eta}_0 = [10.5, 35.5, -36, 0, 0, \pi/2]^T$
- **Task Variable & Dimension:** 3D spatial position error $`\boldsymbol{e} = {}^w\boldsymbol{x}_{\text{goal}} - {}^w\boldsymbol{x}_{\text{vehicle}} \in \mathbb{R}^3`$ ($m = 3$).
- **Activation:** Permanently active equality task ($\boldsymbol{A} = \boldsymbol{I}_{3 \times 3}$).
- **Task Jacobian:**

$$
\boldsymbol{J} = \begin{bmatrix} \mathbf{0}_{3 \times 7} & {}_v^w\boldsymbol{R} & \mathbf{0}_{3 \times 3} \end{bmatrix} \in \mathbb{R}^{3 \times 13}
$$
- **Reference Rate:** $`\dot{\bar{\boldsymbol{x}}} = \text{Saturate}\left(\gamma ({}^w\boldsymbol{x}_{\text{goal}} - {}^w\boldsymbol{x}_{\text{vehicle}}), v_{\max}\right)`$.

#### 1.1 Extension of Exercise 1: Full 6D Vehicle Pose Control (`TaskVehiclePositionOrientation.m`)
- **Objective:** Extended 6-DOF Cartesian position and orientation tracking driving both position origin $`O_v`$ and attitude $`{}_v^w\boldsymbol{R}`$ to a desired 6D target pose frame $`{}^w\mathbf{T}_{gv}`$.
- **Task Variable & Dimension:** 6D spatial position and orientation tracking errors ($`m = 6`$).
- **Activation:** Permanently active equality task ($`\boldsymbol{A} = \boldsymbol{I}_{6 \times 6}`$).
- **Task Jacobian:**

$$
\boldsymbol{J} = \begin{bmatrix}
\mathbf{0}_{3 \times 7} & \mathbf{0}_{3 \times 3} & {}_v^w\boldsymbol{R} \\
\mathbf{0}_{3 \times 7} & {}_v^w\boldsymbol{R} & \mathbf{0}_{3 \times 3}
\end{bmatrix} \in \mathbb{R}^{6 \times 13}
$$

#### 2. Exercise 2: Vehicle Horizontal Attitude Control Task (`TaskVehicleHorizontalAttitude.m`)
- **Objective:** Maintain vehicle horizontal stability by keeping its vertical body axis $`\boldsymbol{k}_v`$ aligned with the world vertical axis $`\boldsymbol{k}_w = [0, 0, 1]^T`$ within a safety threshold, leaving yaw rotation completely free.
- **Initial Pose:** $`\boldsymbol{\eta}_0 = [10.5, 35.5, -36, -\pi/3, \pi/3, \pi/2]^T`$
- **Task Variable & Dimension:** Scalar tilt angle $`\theta = \|\text{ReducedVersorLemma}(\boldsymbol{k}_w, \boldsymbol{k}_v)\| \in \mathbb{R}`$ ($`m = 1`$).
- **Safety Condition:** Inequality task requiring $`\theta \le \theta_{\max}`$ (misalignment norm $`< 0.2\text{ rad}`$).
- **Activation:** Continuous sigmoidal function $`a(\theta) \in [0, 1]`$ with buffer margin $`\Delta = 0.05\text{ rad}`$:
  - $`a(\theta) = 0`$ when $`\theta \le \theta^* = \theta_{\max} - \Delta`$ (Safe / Inactive).
  - $`0 < a(\theta) < 1`$ in transition zone $`(\theta^*, \theta_{\max})`$.
  - $`a(\theta) = 1`$ when $`\theta \ge \theta_{\max}`$ (Fully Active).
- **Task Jacobian:**

$$
\boldsymbol{J} = \begin{bmatrix} \mathbf{0}_{1 \times 7} & \mathbf{0}_{1 \times 3} & ({}^v\boldsymbol{n})^T \end{bmatrix} \in \mathbb{R}^{1 \times 13}
$$

- **Reference Rate:** $`\dot{\bar{x}} = \lambda(\theta^* - \theta)`$ with $`\lambda > 0`$.

#### 3. Exercise 3: Vehicle Minimum Altitude Safety Control Task (`TaskVehicleMinimumAltitude.m`)
- **Objective:** Maintain a safe vehicle clearance above the seafloor seabed ($h \ge h_{\min} = 3.0\text{ m}$) to prevent underwater collision, utilizing real-time altitude telemetry from the simulator viewer.
- **Initial Pose:** $\boldsymbol{\eta}_0 = [10.5, 35.5, -36, 0, 0, \pi/2]^T$
- **Task Variable & Dimension:** Measured scalar altitude $h \in \mathbb{R}$ ($m = 1$).
- **Safety Condition:** Inequality task requiring $h \ge h_{\min}$ ($h_{\min} = 3.0\text{ m}$).
- **Activation:** Continuous decreasing sigmoidal function $a(h) \in [0, 1]$ with buffer zone $\Delta = 1.0\text{ m}$ ($h^* = h_{\min} + \Delta = 4.0\text{ m}$):
  - $a(h) = 0$ when $h \ge h^*$ (Safe / Inactive).
  - $0 < a(h) < 1$ in buffer zone $(h_{\min}, h^*)$.
  - $a(h) = 1$ when $h \le h_{\min}$ (Fully Active Safety Constraint).
- **Task Jacobian:** $`\boldsymbol{J} = \begin{bmatrix} \mathbf{0}_{1 \times 7} & ({}^v\boldsymbol{k}_w)^T & \mathbf{0}_{1 \times 3} \end{bmatrix} \in \mathbb{R}^{1 \times 13}`$ where $`{}^v\boldsymbol{k}_w = {}_w^v\boldsymbol{R}[0, 0, 1]^T`$ projects the world vertical axis into the vehicle body frame.
- **Reference Rate:** $\dot{\bar{x}} = \lambda (h^* - h)$ with $\lambda > 0$.
- **Test Scenarios Evaluated:**
  1. *Situation 1 (Seafloor Hazard):* Target position $[12.2025, 37.3748, -39.8860]^T\text{ m}$ is too close to seafloor. Altitude task activates at Level 1, overriding descent and hovering safely at $h^* = 4.0\text{ m}$.
  2. *Situation 2 (Safe Trajectory):* Target position $[10.5, 37.5, -38]^T\text{ m}$ remains clear of seafloor. Altitude task remains inactive ($a = 0$).

#### 4. Exercise 4: Multiple Actions & Autonomous Vehicle Landing (`TaskVehicleLanding.m` & Action Manager)
- **Objective:** Execute a two-phase mission consisting of safe cruising navigation followed by autonomous vertical descent and touchdown onto the seafloor ($`h \to 0\text{ m}`$).
- **Initial Pose:** $`\boldsymbol{\eta}_0 = [48.5, 11.5, -33.0, 0, 0, \pi/2]^T`$
- **Navigation Target:** $`\boldsymbol{p}_{\text{goal}} = [50.0, -12.5, -33.0]^T\text{ m}`$, $`\text{RPY}_{\text{goal}} = [0^\circ, 0^\circ, 0^\circ]`$
- **Multi-Action Mission Architecture:**
  - **Action 1 (`move_vehicle`):** Safe navigation phase. Stack: Minimum Altitude, Horizontal Attitude, Vehicle 6D Pose
  - **Action 2 (`landing_vehicle`):** Seafloor touchdown phase. Stack: Vehicle Landing, Horizontal Attitude, Vehicle 3D Position
- **Landing Task Definition (`TaskVehicleLanding.m`):**
  - **Task Variable & Dimension:** Scalar altitude $`h \in \mathbb{R}`$ ($`m = 1`$).
  - **Objective:** Equality objective driving $`h \to h^* = 0\text{ m}`$.
  - **Activation:** Permanently active equality task ($`\boldsymbol{A} = \boldsymbol{I}_{1 \times 1}`$).
  - **Task Jacobian:**

  $$
  \boldsymbol{J} = \begin{bmatrix} \mathbf{0}_{1 \times 7} & ({}^v\boldsymbol{k}_w)^T & \mathbf{0}_{1 \times 3} \end{bmatrix} \in \mathbb{R}^{1 \times 13}
  $$

  - **Reference Rate:** $`\dot{\bar{x}} = -\lambda h`$, with latching flag driving $`\dot{\bar{x}} = 0`$ once touchdown is detected ($`h \le 0.01\text{ m}`$).
- **Dynamic Seafloor Goal Estimation:** Upon triggering the proximity threshold ($`\|\boldsymbol{e}_p\| < 0.2\text{ m}`$, $`\|\boldsymbol{e}_o\| < 0.2\text{ rad}`$), the seafloor target depth is calculated dynamically from live sensor telemetry:

$$
z_{\text{seafloor}} = z_{\text{vehicle}} - \text{altitude}
$$

- **Smooth Action Transitions ($`\mathcal{U}`$):** Uses the global Unified Task List $`\mathcal{U}`$ inside `ActionManager.m` to eliminate matrix dimension discontinuities. Task activations transition smoothly over a duration $`t_{\text{trans}} = 3.0\text{ s}`$ via bell-shaped functions $`a_p(t)`$: $`a_{\text{effective}}(t) = a_i(\boldsymbol{c}) \cdot a_p(t)`$.
---

### Repository Structure (Assignment 1)

```text
assignment_1/
├── RobustMain.m                         # Main execution script and mission manager
├── ActionManager.m                      # Task stack, unified list solver, and iCAT manager
├── UvmsModel.m                          # UVMS state, kinematic transforms and limits
├── UvmsSim.m                            # Fixed-step explicit Euler kinematic simulator
├── SimulationLogger.m                   # Signal logger and plotting utility
├── UnityInterface.m                     # UDP interface for 3D visualizer
├── tpik/
│   ├── Task.m                           # Abstract base class for control tasks
│   ├── TaskTool.m                       # 6D Tool pose control task
│   ├── TaskVehiclePosition.m            # Exercise 1: 3D Vehicle position task
│   ├── TaskVehiclePositionOrientation.m # Extension: Full 6D Vehicle pose task
│   ├── TaskVehicleHorizontalAttitude.m  # Exercise 2: Vehicle tilt safety task
│   ├── TaskVehicleMinimumAltitude.m     # Exercise 3: Minimum altitude safety task
│   └── TaskVehicleLanding.m             # Exercise 4: Autonomous seafloor landing task
├── tools/                               # Frame transformations and math functions
├── icat/                                # Saturated iCAT priority solver
└── robust_robot/                        # Generated 7-DOF arm kinematics and Jacobian

```  

### Execution Steps (Assignment 1)
1. Open MATLAB and set the working directory to `assignment_1/`.
2. Launch the 3D Unity visualization environment (`robustsim.x86_64` on Linux).
3. Set `exercise_number` in `RobustMain.m` (1.1, 1.2, 2, 3.1, 3.2, or 4).
4. Run the main simulation script:
``` text
    RobustMain
```
5. State histories (joint coordinates, vehicle pose, task activations, reference rates) will plot automatically upon completion.

---

---

## Assignment 2: Bi-Manual Cooperative Manipulation (Franka Panda)

This assignment focuses on the kinematic modeling and task-priority control of a dual-arm system comprising two 7-DOF Franka Emika Panda manipulators ($14\text{ DOFs}$ total) manipulating a shared rigid object.

The joint velocity control vector is defined as:

$$\dot{\mathbf{q}} = \begin{bmatrix} \dot{\mathbf{q}}_{\text{left}} \\ \dot{\mathbf{q}}_{\text{right}} \end{bmatrix} \in \mathbb{R}^{14}$$

---

### Kinematic Setup & Transformations

- **Left Arm Base Frame** ($`\mathbf{wTb}_{\text{left}}`$): Placed at the world origin ($`\boldsymbol{I}_{4 \times 4}`$).
- **Right Arm Base Frame** ($`\mathbf{wTb}_{\text{right}}`$): Positioned at $`[1.06, -0.01, 0.0]^T\text{ m}`$ relative to the left arm and rotated by $`180^\circ`$ ($`\pi`$) around the world $`z`$-axis:

  $$
  \mathbf{wTb}_{\text{right}} = \begin{bmatrix} \mathbf{R}_z(\pi) & [1.06, -0.01, 0.0]^T \\ \mathbf{0}_{1 \times 3} & 1 \end{bmatrix}
  $$

- **Tool Frame Offset** ($`\mathbf{eTt}`$): Extends each end-effector by $`0.2104\text{ m}`$ along its $`z`$-axis with a $`-44.99^\circ`$ tool rotation:

  $$
  \mathbf{eTt} = \begin{bmatrix} \mathbf{R}_z(-44.9949^\circ) & [0.0, 0.0, 0.2104]^T \\ \mathbf{0}_{1 \times 3} & 1 \end{bmatrix}
  $$

---

### Phase 1: Reaching & Object Alignment (`BimanualMain.m`)

In Phase 1, both manipulators independently reach toward opposite sides of a rigid object centered at $`\mathbf{p}_{\text{obj}} = [0.50, 0, 0.59]^T\text{ m}`$ with length $`L = 0.12\text{ m}`$.

#### Tool Goal Definitions (World Frame $`\langle w \rangle`$)

To position the grippers facing downward toward the table with an inward $`30^\circ`$ grasp tilt:

- **Left Tool Goal Position:** $`\mathbf{p}_{\text{left}} = [0.44, 0.0, 0.59]^T\text{ m}`$
- **Left Tool Goal Orientation:** $`\mathbf{R}_{\text{left}} = \mathbf{R}_{\text{RPY}}(\pi, -30^\circ, 0^\circ)`$
- **Right Tool Goal Position:** $`\mathbf{p}_{\text{right}} = [0.56, 0.0, 0.59]^T\text{ m}`$
- **Right Tool Goal Orientation:** $`\mathbf{R}_{\text{right}} = \mathbf{R}_{\text{RPY}}(\pi, +30^\circ, 0^\circ)`$

#### Task Priority Hierarchy (`goToObjectTasks`)

The iCAT solver processes tasks for both arms in a strict 4-level priority stack:

1. **Priority 1: Level-1 Safety Objectives**
   - **Joint Limits Safety (`TaskJointLimits.m`):** Inequality safety task ($m = 7$ per arm) keeping joint angles within mechanical bounds ($q_{\min, i} \le q_i \le q_{\max, i}$) using a diagonal activation matrix $\mathbf{A}$ active within buffer margin $\Delta_q = 0.05\text{ rad}$.
   - **Minimum Altitude Safety (`TaskMinimumAltitude.m`):** Inequality safety task ($m = 1$ per arm) preventing table surface collisions ($z_{\text{tool}} \ge z_{\min} = 0.15\text{ m}$) using a continuous sigmoidal activation function $a(z) \in [0, 1]$.
   - **Tool Collision Avoidance (`TaskToolCollisionAvoidance.m`):** 1D inequality safety task ($m = 1$) maintaining inter-tool clearance distance $d = \|\mathbf{p}_{t,\text{left}} - \mathbf{p}_{t,\text{right}}\| \ge d_{\min} = 0.06\text{ m}$ with buffer threshold $d^* = 0.10\text{ m}$.

2. **Priority 2: Singularity Avoidance (`TaskManipulability.m`)**
   - **Type:** Inequality prerequisite task ($m = 1$ per arm).
   - **Objective:** Maintains Yoshikawa's manipulability index $\mu(\mathbf{q}) = \sqrt{\det(\mathbf{J}\mathbf{J}^T)} \ge \mu_{\min} = 0.02$ with activation threshold $\mu^* = 0.03$.

3. **Priority 3: 6D Cartesian Tool Control (`TaskTool.m`)** 
   - **Type:** Permanently active equality task ($m = 6$ per arm).
   - **Objective:** Drives tool origin position and RPY orientation to match target grasp poses ($[0.44, 0, 0.59]^T\text{ m}$ and $[0.56, 0, 0.59]^T\text{ m}$ with $\pm 30^\circ$ pitch tilt).

---

### Phase 2: Cooperative Grasp & Transport (`moveObjectTasks`)

Upon reaching target grasp poses ($d_{\text{err}} < 1\text{ mm}$), the action manager switches smoothly to `"move object"`:

- **Object Kinematic Constraint (OKC) (`TaskObjectKinematicConstraint.m`):** Enforced at Priority Level 1 to prevent destructive internal stresses across the rigid object link:
  $$
  \mathbf{J}_{\text{okc}} \dot{\mathbf{q}} =
  \begin{bmatrix} \mathbf{J}_{o,\text{left}} & -\mathbf{J}_{o,\text{right}} \end{bmatrix}
  \begin{bmatrix}
  \dot{\mathbf{q}}_{\text{left}} \\
  \dot{\mathbf{q}}_{\text{right}}
  \end{bmatrix} = \mathbf{0}_{6 \times 1}
  $$
- **Cooperative Object Motion (`TaskMoveObject.m`):** Drives the rigid object frame to its destination pose ${}^w\mathbf{T}_{og} = [0.65, -0.35, 0.28]^T\text{ m}$ while both manipulators maintain firm grasp constraints.

---

### Phase 3: Motion Termination & Safety Hold (`stopTasks`)

Upon arriving within tolerance of the final object goal ($d_{\text{err}} < 2\text{ mm}$), the mission enters Phase 3 per assignment specifications:

- **Action Switching:** ActionManager sets current action to `"stop"`.
- **Task Deactivation:** All transport, tool pose, and kinematic constraint tasks are deactivated.
- **Active Stack:** Only **`TaskMinimumAltitude`** remains active in `stopTasks` to prevent table collisions, while joint velocity references decay to zero ($\dot{\mathbf{q}} = \mathbf{0}_{14 \times 1}$).

---

### Environment Setup & Running the Simulation

#### 1. Python Environment Setup 
Ensure dependencies (`pybullet`, `numpy`) are installed in a local Python virtual environment:
```bash
python3 -m venv ~/robotics_venv
source ~/robotics_venv/bin/activate
pip install pybullet numpy
```

#### 2. Execution steps
1. Start the PyBullet 3D Visualizer (Terminal):
```bash
./robotics_venv/bin/python3 python_bimanual_simulator/python_simulator/franka_panda_simulation.py
```

2. Run MATLAB Kinematic Control:
Open MATLAB in your assignment directory and execute:
```bash
BimanualMain
```

3. Output Analysis:
Upon simulation end ($t = 20\text{ s}$), SimulationLogger.plotAll() plots joint positions, joint velocities, and Cartesian tracking references.

