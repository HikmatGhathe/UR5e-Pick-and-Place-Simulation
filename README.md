# 6-Axis Industrial Robot – Pick-and-Place Simulation

A complete source project for a simulated industrial sorting cell: a six-axis UR5e-dimensional manipulator, parallel gripper, infeed conveyor, virtual photoeye/RGB sensor, two sorting tables and a four-position palletizing station. Built with Python, NumPy and Webots.

**Validation status:** Python offline unit and integration tests passed (see `TEST_RESULTS.txt`). The Webots application is not installed in the authoring environment, so actual Webots scene loading, device feedback and rendered motion have not been verified. This is a kinematics-based educational simulation, not an OEM model, physics-validated digital twin, hardware controller or safety-certified system.

## 1. Run on Windows

1. Extract the entire ZIP into a normal writable folder, e.g. `C:\Projects\UR5e-Pick-and-Place`.
2. Install Webots R2025a (or a newer compatible release) from https://cyberbotics.com/ and Python 3.10 or later (Python 3.11/3.12 recommended) from https://www.python.org/downloads/windows/. Enable the Python launcher or add Python to PATH when installing.
3. Double-click `setup_windows.bat`. It installs NumPy and runs the offline tests. Alternatively open PowerShell in this folder:

   ```powershell
   py -3 -m pip install -r requirements.txt
   py -3 -m unittest discover -s tests -v
   ```

4. In Webots, check **Tools → Preferences → General → Python command** (the exact menu label can vary). It must point to the same Python interpreter in which NumPy is installed. `py -3 -c "import sys; print(sys.executable)"` prints that interpreter path. If using a different interpreter, install NumPy into that interpreter instead.
5. In Webots select **File → Open World** and open `worlds/sorting_cell.wbt`. Open the project as an extracted directory, not inside the ZIP. Allow the simulator to run using the Play/Run toolbar button. Click the 3D viewport once to give it keyboard focus.
6. Press **S**. The robot homes to a raised position over the pickup point, the conveyor generates red, blue and yellow packages, and the cell runs continuously. Webots real-time or fast mode can be used. The first cycle takes several simulated seconds. The on-screen HUD displays mode, state, counters, queue, sensor and faults.

No ROS, external robot mesh, MATLAB, API key, or physical hardware is required. Internet access is needed for the initial software/dependency installation only. `controller` is the module supplied by Webots itself; do not install a similarly named PyPI package.

## 2. Operator controls

| Key | Action |
|---|---|
| S | Start / resume the process |
| X | Stop and pause motion and conveyor; retain work in progress |
| E | Simulated emergency stop, latched until reset |
| R | Reset faults, discard work in progress, clear counters, disarm operation; S required to start |
| M | Toggle AUTO / MANUAL while idle (no active trajectory or held package) |
| G | Arm one pick-and-place cycle in manual mode |
| 1 / 2 / 3 | Select red A / blue B / yellow PALLET for manual feed |
| N | Add one box at the conveyor entrance if space is available |
| F | Toggle continuous automatic feed |
| J | Toggle conveyor jam (fault after 3 simulated seconds with a package present) |
| K | Toggle failed pickup sensor (fault after 3 simulated seconds at pickup) |

Keys are edge-detected. Release a key before pressing it again. In manual mode use **M**, select a color using **1/2/3**, **N** to feed a package, then **G** for a single cycle. Manual mode is intentionally single-cycle operation, not individual joint jogging. Use the actual Webots Pause button only to stop the entire simulation clock; it is different from the simulated machine STOP.

## 3. Cell layout and package routing

All dimensions are in metres, all angles in radians. The world uses an ENU (Z-up) coordinate frame. The robot base is at world Z=0.75. The infeed runs in negative X, stopping at (0.50, -0.28). The arm's tool centre point (TCP) is 0.105 m past the flange. The pickup and drop TCP heights are the tops of the packages. Travel between stations occurs at Z=1.17 m with the tool oriented down.

| Package | Destination | Station centre X/Y |
|---|---|---|
| Red | A | (0.50, 0.26) |
| Blue | B | (0.12, 0.54) |
| Yellow | Pallet | (-0.40, 0.38) |

Up to six packages can be queued on the belt, with at least 0.14 m spacing; additional feed requests are rejected until space becomes available. One package is handled by the robot at a time. Each destination receives a batch in a 2×2 arrangement. Once four boxes are present, that batch is collected automatically before the next delivery to the same destination; lifetime counters persist until reset. The palletizing station models a single layer, not a full multi-layer stacking process.

## 4. Architecture

```text
Webots world (six HingeJoints + two SliderJoints + encoders + package pool)
        |                                    ^
        | keyboard / measured joint state    | motor targets / package poses / HUD
        v                                    |
cell_controller.py ─── RobotArm ─────────────┘
        |
        v
Cell FSM ─── Conveyor ─── PackageSensors
        |
        +── kinematics.py (DH, FK, Jacobian, damped least-squares IK)
        +── trajectory.py (quintic interpolation, duration, preflight checks)
        +── visualization.py (Supervisor pose updates and HUD)
```

The controller executes one scan per 32 ms simulation step. It uses a finite-state machine rather than sleeping or blocking on a motor command. The PLC-style control sequence is:

```text
STOPPED → raised home → WAIT → lower to package → GRASP
  → lift → TRANSFER → move above destination → LOWER
  → RELEASE → lift → RETURN → CYCLE_DONE → WAIT
```

Motion states contain a planned segment, elapsed time, joint encoder convergence check, and timeout. STOP pauses the segment while preserving the package; START resumes it. E-STOP or a fault latches the cell and holds the arm at its measured joint values. RESET must be followed by START. The program writes state transitions and faults to `controllers/cell_controller/cell.log` each run.

## 5. Robot model and algorithms

### Forward kinematics

The world uses a local six-axis model with the nominal UR5e Denavit–Hartenberg geometry (not the official Cyberbotics/OEM mesh). Its joint anchors, endpoint translations and endpoint rotations are generated from the same standard DH values as the controller:

| Joint | a (m) | d (m) | alpha |
|---|---:|---:|---:|
| 1 | 0 | 0.1625 | π/2 |
| 2 | -0.425 | 0 | 0 |
| 3 | -0.3922 | 0 | 0 |
| 4 | 0 | 0.1333 | π/2 |
| 5 | 0 | 0.0997 | -π/2 |
| 6 | 0 | 0.0996 | 0 |

Each joint transform is `Rz(theta) Tz(d) Tx(a) Rx(alpha)`. Multiplying all six transforms and the tool offset produces the TCP position and orientation. The controller builds the analytic geometric Jacobian from joint origins and axes. The runtime adapter compares forward kinematics from measured encoders with the Webots TCP marker once per second; a gross mismatch is treated as a fault rather than silently continuing.

### Inverse kinematics

The controller solves a six-dimensional target pose (position plus downward orientation) with damped least squares. For error vector e and weighted Jacobian J, the step is `J.T @ solve(J @ J.T + lambda**2 * I, e)`. Iteration limits, bounded joint steps, convergence thresholds and workspace checks prevent indefinite iteration. A consistent shoulder/elbow/wrist seed is used across the fixed cell layout to avoid switching to another IK branch. The controller rejects an unreachable pose instead of moving toward it.

### Trajectory generation and limits

Each movement uses quintic time scaling `s(u)=10u³−15u⁴+6u⁵` for zero velocity/acceleration at the endpoints. Segment duration is chosen conservatively to respect configured joint velocity and acceleration limits. The planner samples 51 points before commanding a segment, checks joint angles, radial and work-surface limits, and sampled nonadjacent-link distances. The robot moves up before traversing between stations and lowers only at the destination.

These are **coarse geometric guards**, not continuous collision detection or proof of collision-free motion. The world intentionally uses kinematic joints, with no rigid-body contact or motor-force simulation; the gripper's fingers are driven by SliderJoints but boxes are attached through a Supervisor transform after the grasp dwell, not friction/contact physics. Conveyor displacement and photoeye/RGB measurements are software models; they are not camera image recognition or optical ray simulation. The E-STOP is a teaching feature, not a safety-rated stop.

### Configuration

`controllers/cell_controller/config.json` contains cell layout, belt speed, feed timing, queue size, motion limits and box dimensions. The default geometry is the tested layout. Keep the queue capacity at six or less, station capacity at four, and use only A/B/PALLET. If editing physical layout or dimensions, run `py -3 tools/generate_world.py` to regenerate the world, then rerun the tests. Revalidate every target and path after changes; arbitrary alternative geometry is not guaranteed reachable. `kinematics.py` contains the nominal robot geometry and tool offset.

## 6. Test scenarios

| Scenario | Steps | Expected |
|---|---|---|
| Automatic sorting | Run, press S | Red to A, blue to B, yellow to pallet; counters increase independently |
| Accumulation | AUTO, F enabled | Multiple infeed packages wait with minimum spacing |
| Manual single cycle | Idle M, 2, N, G | One blue box sorted, then WAIT |
| Stop/resume | X while holding a box, then S | Box stays attached, cycle resumes |
| E-stop | E while moving; S then R then S | S is blocked until reset; recovery starts a new batch |
| Jam | J while belt contains boxes | Latched jam fault after 3 seconds, R then S recovers |
| Sensor fault | K before box arrives at pickup | Latched sensor fault when pickup timeout occurs |
| Full batch | Run several cycles | 2×2 pallet/tray fills; automatic collection before next delivery |

Run `run_tests.bat` or `py -3 -m unittest discover -s tests -v` to check the offline model. `TEST_RESULTS.txt` records the successful test run, including 15 consecutive completed cycles (5 per destination), FK/IK, Jacobian, trajectory limits, sensor classification, accumulation, stop/resume and fault recovery. The tests use an ideal joint adapter, not Webots. For actual Webots validation, verify the HUD, joint motion and TCP marker, sensor/counter behavior, and run all the manual scenarios above. If you see `DH/world TCP mismatch`, send the Webots console and `cell.log` for debugging; do not disable the check merely to conceal a model mismatch.

## 7. Files

```text
UR5e-Pick-and-Place/
├── worlds/sorting_cell.wbt       # self-contained 3D scene, no remote PROTO assets
├── controllers/cell_controller/
│   ├── cell_controller.py       # Webots entry point
│   ├── cell.py                  # FSM, motion execution and fault control
│   ├── robot_arm.py             # motor and encoder adapter
│   ├── kinematics.py            # UR5e DH chain, FK and IK
│   ├── trajectory.py            # trajectory and geometric guards
│   ├── conveyor.py              # packages, belt and station inventory
│   ├── sensors.py               # virtual photoeye and RGB classifier
│   ├── visualization.py         # scene packages and on-screen controls
│   └── config.json
├── tools/generate_world.py      # reproducible world generation
├── tests/test_cell.py           # offline tests
├── requirements.txt
├── setup_windows.bat
├── run_tests.bat
├── TEST_RESULTS.txt
└── README.md
```

## References

- Universal Robots, nominal DH parameters: https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/
- Webots, Supervisor: https://cyberbotics.com/doc/reference/supervisor
- Webots, motor: https://cyberbotics.com/doc/reference/motor
- Webots, physics and kinematics mode: https://cyberbotics.com/doc/reference/physics
- Webots, keyboard: https://cyberbotics.com/doc/reference/keyboard

This independent project is intended for educational and interview demonstration purposes. UR5e is a product designation of Universal Robots; no OEM certification or affiliation is claimed.
