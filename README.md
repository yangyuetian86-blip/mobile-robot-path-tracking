# Mobile Robot Path Tracking Simulation

## 1. Project Overview

This project implements a simple 2D mobile robot path tracking simulation in Python.

The goal is to simulate a mobile robot following a predefined reference path using a kinematic model and a heading-based tracking controller. The project includes robot motion modeling, controller design, numerical simulation, tracking error evaluation, and result visualization.

This project is part of my robotics and control portfolio. It demonstrates basic experience in mobile robot modeling, path tracking control, Python simulation, and result analysis.

---

## 2. Robot Model

The mobile robot is modeled using a simple unicycle kinematic model:

```text
x_dot = v * cos(theta)
y_dot = v * sin(theta)
theta_dot = omega
```

where:

```text
x, y      robot position
theta     robot heading angle
v         linear velocity
omega     angular velocity
```

The robot state is updated step by step using discrete-time numerical simulation.

---

## 3. Control Method

A heading-based path tracking controller is used.

At each simulation step, the controller:

1. Finds the nearest point on the reference path.
2. Selects a lookahead target point.
3. Computes the desired heading angle toward the target point.
4. Calculates the heading error.
5. Generates angular velocity using proportional control.

The control law is:

```text
omega = k_omega * heading_error
```

This simple controller allows the robot to correct its heading direction and converge to the reference path.

---

## 4. Simulation Setup

The reference path is an S-shaped curve generated using a sinusoidal function.

The robot starts with an initial lateral offset from the reference path. During the simulation, the controller guides the robot back to the path and tracks it until the end of the reference trajectory.

Main simulation parameters:

```text
time step:        0.05 s
linear velocity:  1.0 m/s
controller gain:  2.5
reference path:   S-shaped curve
```

---

## 5. Results

### Trajectory Tracking

The robot starts with an initial offset and gradually converges to the reference path. The simulated trajectory follows the S-shaped path closely after the initial correction.

<p align="center">
  <img src="results/trajectory_tracking.png" width="650">
</p>

### Tracking Error

The tracking error decreases rapidly from the initial offset and remains small after convergence.

<p align="center">
  <img src="results/tracking_error.png" width="650">
</p>

---

## 6. Result Analysis

The trajectory plot shows that the robot successfully follows the reference path using the heading-based controller. Although the robot starts away from the reference path, it quickly corrects its heading and converges to the desired trajectory.

The tracking error plot shows an initial error of about 1 meter, which decreases rapidly during the first few seconds. After convergence, the error remains close to zero with only small oscillations.

These small oscillations may be caused by the simple proportional heading controller and the lookahead target selection. More advanced controllers, such as Pure Pursuit, Stanley control, or model predictive control, could be compared in future work.

---

## 7. Project Structure

```text
mobile-robot-path-tracking/
├── README.md
├── requirements.txt
├── .gitignore
├── src/
│   ├── robot_model.py
│   ├── controller.py
│   ├── simulation.py
│   └── plot_results.py
├── results/
│   ├── trajectory_tracking.png
│   └── tracking_error.png
└── docs/
    └── project_summary.md
```

---

## 8. How to Run

Install dependencies:

```bash
pip install -r requirements.txt
```

Run the simulation:

```bash
python src/simulation.py
```

The generated figures will be saved in:

```text
results/
```

---

## 9. Dependencies

The project uses the following Python packages:

```text
numpy
matplotlib
pandas
```

---

## 10. What I Learned

Through this project, I practiced:

* Mobile robot kinematic modeling
* Path tracking controller implementation
* Numerical simulation in Python
* Tracking error evaluation
* Result visualization using Matplotlib
* Project organization for a robotics portfolio

---

## 11. Future Work

Possible future improvements include:

* Comparing different tracking controllers, such as Pure Pursuit, Stanley control, and PID-based tracking.
* Testing different reference paths, such as circular paths, waypoint-based paths, and sharp-turn paths.
* Adding velocity control.
* Adding sensor noise and external disturbances.
* Evaluating tracking performance using RMSE, maximum error, and mean error.
* Extending the simulation to ROS or Gazebo in the future.
