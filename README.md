# KUKA KR 6 kinematics in NumPy

[![CI](https://github.com/Janga786/kuka-kr6-kinematics/actions/workflows/ci.yml/badge.svg)](https://github.com/Janga786/kuka-kr6-kinematics/actions/workflows/ci.yml)

Give it the joint angles of a KUKA KR 6 R900, a six-joint industrial arm, and it computes where the tool is. Give it a
tool pose and it computes the joint angles in one step, without iterating. It also has the Jacobian and two kinds of
trajectory. About 1,200 lines of NumPy, with 48 tests. At 100 random poses, pose to joint angles and back agrees within
1 µm. At 30, the Jacobian agrees with finite differences within 1e-5.

This is coursework: my final project for Intro to Robotics (ENGR 431) at Fort Lewis College in spring 2026, cleaned up
into a package. It is math and simulation only. It has never run on a real arm.

<img src="animations/task_space_motion.gif" alt="Stick figure of the arm. Its tool follows a straight line." width="48%"/>
<img src="animations/urdf_vs_stick.gif" alt="The stick figure and the generated 3D model making the same motion side by side." width="48%"/>

## Run it

Needs Python 3.10 or newer and `make`.

```bash
git clone https://github.com/Janga786/kuka-kr6-kinematics.git
cd kuka-kr6-kinematics
python3 -m venv .venv && source .venv/bin/activate
make dev     # installs the package and the test tools
make test    # 48 tests, a few seconds
make all     # redraws every figure and animation, about a minute
```

`make all` writes over the images in `figures/` and `animations/`.

```python
import numpy as np
from kr6_kinematics import Q_READY, ik_position, kr6_fk

tool = kr6_fk(Q_READY)                # joint angles to tool pose
q = ik_position(tool, elbow_up=True)  # tool pose to joint angles
print(np.allclose(kr6_fk(q).A, tool.A))  # True
```

## What is in it

- [`dh.py`](kr6_kinematics/dh.py): one table of link lengths and angles, and the forward model. The link lengths
  are only here.
- [`ik.py`](kr6_kinematics/ik.py): inverse kinematics. The last three joint axes meet in one point, so geometry gives
  the first three joints and the rotation that is left gives the last three.
- [`jacobian.py`](kr6_kinematics/jacobian.py): joint speeds to tool speed, and how close the arm is to a singularity.
- [`trajectories.py`](kr6_kinematics/trajectories.py): a quintic, and a trapezoidal speed profile (LSPB).
- [`urdf_builder.py`](kr6_kinematics/urdf_builder.py): writes the arm as a URDF file from the same table.

`spatialmath` holds the 4x4 matrices, `urchin` reads the URDF back, and `matplotlib` draws. None of them does the
kinematics. The equations and the sources are in [`docs/math.md`](docs/math.md).

## How it is checked

CI runs the tests on Python 3.10, 3.11 and 3.12, on Ubuntu and macOS.

| Check | Result |
|---|---|
| Jacobian against finite differences ([test](tests/test_jacobian.py)) | Within 1e-5 at 30 random poses. The [script](scripts/jacobian_singularities.py) prints 3e-10 as the worst of 50 |
| Joint angles to pose and back ([test](tests/test_ik.py)) | Within 1 µm at 100 random poses, shoulder in front, each joint within about 2 rad and joint 5 away from 0 |
| Same, shoulder turned back | Within 1 nm at 200 random poses, or `ValueError` when out of reach |
| Out of reach, NaN, infinity | `ValueError` |
| Wrist reach with all joints at zero ([test](tests/test_dh.py)) | 900 mm. KUKA publishes 901 mm |
| URDF read back by `urchin` ([test](tests/test_urdf.py)) | Within 50 µm. The [script](scripts/urdf_demo.py) prints 1.9 µm |
| Trajectories ([test](tests/test_trajectories.py)) | Start and end values hold, and the curve is the same at any start time |

The URDF comes from the same table as the forward model. That check covers the export, not the link lengths.

## A limitation this page had wrong

Until December 2026, `ik_position` answered every request. For a point 5 m away it returned a pose 4 m short of it, with
no error. The cause was one line that clipped an impossible cosine into range. The same line made the "shoulder back"
solutions miss some targets, and this page blamed the wrist math for that. Now a target out of reach raises
`ValueError`, and the shoulder-back solutions land on every target they can reach.

## Joint directions

The link lengths come from the [ROS-Industrial model](https://github.com/ros-industrial/kuka_experimental) of this arm.
Joints 1, 4, 5 and 6 turn the opposite way here. With those four angles negated, both models put the tool in the same
place, with a fixed half turn at the flange. Check every joint direction before any of these angles go to a robot.

## Gallery

| | |
|---|---|
| <img src="figures/ik_branches.png" alt="Four stick figures of the arm, each reaching the same point in a different pose." width="100%"/><br/>Four ways to reach one target | <img src="figures/wrist_singularity_sweep.png" alt="Two curves that fall to zero as joint 5 goes to zero." width="100%"/><br/>The wrist singularity at joint 5 = 0 |
| <img src="figures/quintic_profile.png" alt="Position, speed and acceleration of a quintic move over two seconds." width="100%"/><br/>Quintic move, 0 to 0.8 rad in 2 s | <img src="animations/velocity_arrows.gif" alt="The moving arm with arrows for the linear and angular speed of the tool." width="100%"/><br/>Tool speed from the Jacobian |

More in [`figures/`](figures) and [`animations/`](animations).

## Limitations

- `ik_position` returns one of up to eight solutions and does not check joint limits. Use `in_limits`. Its angles stay
  within half a turn each way, although joints 2, 4 and 6 can go further.
- It does not check that the rotation part of the target is a rotation.
- Close to a singularity `ik_velocity` returns very large joint speeds, not an error. Compare them with `QD_MAX`.
- No test compares the link lengths with a second source. The reach test allows 5 mm.
- The URDF has cylinders for links and placeholder masses. Do not use it for dynamics.
- No collision checks.

## License

MIT, see [LICENSE](LICENSE). To cite it, use [CITATION.cff](CITATION.cff).
