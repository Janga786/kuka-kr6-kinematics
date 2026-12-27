# The math and the arm

Background for the [README](../README.md): the equations behind each module, the numbers for the arm, and the sources.

## 1. Standard-DH link transform

Every revolute link contributes a homogeneous transform of the form

```math
T_{i-1}^{\,i}(\theta_i) \;=\; R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)
\;=\;
\begin{bmatrix}
c\theta & -s\theta\,c\alpha &  s\theta\,s\alpha & a\,c\theta \\
s\theta &  c\theta\,c\alpha & -c\theta\,s\alpha & a\,s\theta \\
0       & s\alpha           & c\alpha           & d \\
0       & 0                 & 0                 & 1
\end{bmatrix}.
```

Composing six of these yields the flange pose $`T_0^6(q) = \prod_{i=1}^6 T_{i-1}^{\,i}(\theta_i + \theta_{0,i})`$.

## 2. Geometric Jacobian

For a serial chain of revolute joints, the *i*-th column of the 6 × 6 base-frame Jacobian is

```math
J_i(q) \;=\; \begin{bmatrix} \hat z_i \times (p_e - p_i) \\ \hat z_i \end{bmatrix},
\qquad
\begin{bmatrix} v_e \\ \omega_e \end{bmatrix} \;=\; J(q)\,\dot q,
```

with $\hat z_i$ the joint axis and $p_i, p_e$ the joint and end-effector positions in the base frame. Because the manipulator is non-redundant, inverse velocity kinematics reduces to `np.linalg.solve(J, twist)`.

## 3. Pieper's spherical-wrist decoupling

The KR 6's wrist axes (A4, A5, A6) intersect at a common point. For any target pose $(R_d, p_d)$, the wrist centre is

```math
p_{\mathrm{wc}} \;=\; p_d - d_6\,R_d\,\hat z,
```

so $q_1, q_2, q_3$ are determined by the planar 2-link geometry of the upper arm and the effective forearm, and $q_4, q_5, q_6$ are recovered by ZYZ-Euler decomposition of $`R_3^6 = (R_0^3)^{\!\top} R_d`$. There are at most eight solutions; `ik_position` returns one, selected by `elbow_up` and `shoulder_front`. If the wrist centre is too far away or too close, the triangle does not close and `ik_position` raises `ValueError`.

## 4. Quintic time-scaling

A 5th-order polynomial $q(t) = \sum_{k=0}^{5} a_k t^k$ has six coefficients, exactly enough to satisfy boundary $q, \dot q, \ddot q$ on both ends. The coefficients are the unique solution of a 6 × 6 linear system. In the code (`kr6_kinematics.trajectories.quintic`) this is solved with `np.linalg.solve`, with $t$ counted from the start of the move. With zero velocity and acceleration at both ends, the result is the minimum-jerk profile.

## 5. The arm

| Parameter | Value | Source |
| :--- | :--- | :--- |
| Model | KUKA KR 6 R900 sixx (KR AGILUS family), 6 revolute joints | |
| Link lengths | `KR6_SDH` in [`dh.py`](../kr6_kinematics/dh.py) | ROS-Industrial URDF |
| Reach | 0.901 m to wrist centre, 0.981 m to flange | From the link lengths: 0.025 + 0.455 + √(0.420² + 0.035²), then + 0.080 |
| Joint limits q\_min (deg) | [−170, −190, −120, −185, −120, −350] | ROS-Industrial URDF |
| Joint limits q\_max (deg) | [+170, +45, +156, +185, +120, +350] | ROS-Industrial URDF |
| Joint speeds q̇\_max (rad/s) | [6.28, 5.24, 6.28, 6.65, 6.77, 10.73] | ROS-Industrial URDF |
| Payload | 6 kg max (3 kg rated for optimal cycle time) | KUKA manual, not re-checked |
| Repeatability | ± 0.03 mm (ISO 9283) | KUKA manual, not re-checked |
| Working envelope | 2.85 m³ | KUKA manual, not re-checked |

No calculation uses the last three rows.

## References

1. M. W. Spong, S. Hutchinson, and M. Vidyasagar. *Robot Modeling and Control*. Wiley, 2nd ed., 2020.
2. B. Siciliano, L. Sciavicco, L. Villani, and G. Oriolo. *Robotics: Modelling, Planning and Control*. Springer, 2010.
3. D. L. Pieper. "The Kinematics of Manipulators Under Computer Control." Stanford AIM-72, 1968.
4. T. Yoshikawa. "Manipulability of robotic mechanisms." *IJRR* 4(2), 1985, pp. 3–9.
5. KUKA Roboter GmbH. *KR 6 R900 sixx, Operating Instructions*, 2015.
6. ROS-Industrial. `kuka_experimental/kuka_kr6_support`: KR 6 URDFs and meshes. <https://github.com/ros-industrial/kuka_experimental>
7. P. Corke. *Robotics, Vision and Control* (Python edition). Springer, 2023. (`spatialmath-python`)
