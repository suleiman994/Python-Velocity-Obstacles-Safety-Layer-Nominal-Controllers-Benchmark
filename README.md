# Python Velocity Obstacles Safety Layer + Nominal Controllers Benchmark

<p align="center">
  <img src="results/radius_0_28_animation.gif" width="700">
</p>

This project benchmarks a **Velocity Obstacles / Collision Cone Safety Layer** applied on top of different nominal controllers for a 2D mobile robot.

The main control architecture is:

```text
Nominal Controller
        ↓
Velocity Obstacles Safety Layer
        ↓
Safe velocity command
        ↓
Unicycle mobile robot
```

The robot must move from a start position to a goal while avoiding **10 circular obstacles**. The same obstacle layout is tested with increasing obstacle radii to study how the safety layer behaves as the environment becomes more difficult.

---

## Main Goal

The goal of this project is to understand how a **local velocity-based safety layer** affects different nominal controllers.

The benchmark compares the following nominal controllers:

* Go-to-Goal Controller
* Pure Pursuit Controller
* PID Tracking Controller
* LQR Tracking Controller
* MPC Tracking Controller
* RRT Path Follower

All controllers are combined with the same safety layer:

```text
Velocity Obstacles Safety Layer
```

The benchmark evaluates:

* Goal reaching
* Collision avoidance
* Minimum safety margin
* Path length
* Control smoothness
* Computation time
* Number of safety interventions
* Final distance to the goal

---

## Scientific Motivation

Safety tools such as Velocity Obstacles, Control Barrier Functions, Artificial Potential Fields, Control Invariant Sets, and Chance Constraints are usually not complete navigation systems by themselves.

A correct mobile robot navigation architecture is usually:

```text
Global Planner
        ↓
Nominal Controller
        ↓
Safety Filter
        ↓
Robot Command
```

This project focuses on one safety filter:

```text
Velocity Obstacles / Collision Cone Safety Layer
```

and studies how it performs when combined with different nominal controllers.

---

## Important Scientific Note

The results show that the Velocity Obstacles safety layer achieved **collision-free behavior in all 24 experiments**.

However, most controllers did not reach the goal.

This is an important robotics lesson:

```text
Velocity Obstacles can prevent unsafe velocities,
but they do not replace global planning.
```

In other words:

```text
Velocity Obstacles = local safety filter
Global planner = global navigation strategy
Nominal controller = path or goal tracking
```

The best performance occurred when the safety layer was combined with the **RRT Path Follower**, because RRT provided a global obstacle-aware path and the Velocity Obstacles layer only corrected unsafe local velocities.

---

# Robot Model

The robot is modeled as a unicycle mobile robot:

```text
x_dot     = v cos(theta)
y_dot     = v sin(theta)
theta_dot = omega
```

The control command is:

```text
u = [v, omega]
```

where:

* `v` is the linear velocity
* `omega` is the angular velocity

The simulation uses Euler discretization:

```text
x_next     = x + v cos(theta) dt
y_next     = y + v sin(theta) dt
theta_next = theta + omega dt
```

This model is common for differential-drive mobile robot navigation.

---

# Environment

The environment contains:

```text
Start position: [-4.4, -3.4]
Goal position:  [ 4.4,  3.4]
Number of obstacles: 10
Robot model: unicycle mobile robot
Safety layer: Velocity Obstacles
```

The obstacle centers are fixed, but the obstacle radius changes across scenarios:

```text
Scenario 1: obstacle radius = 0.12
Scenario 2: obstacle radius = 0.20
Scenario 3: obstacle radius = 0.28
Scenario 4: obstacle radius = 0.36
```

This creates progressively harder navigation scenarios.

---

# Benchmark Architecture

Each experiment follows this pipeline:

```text
state x
  ↓
nominal controller
  ↓
u_nom = [v_nom, omega_nom]
  ↓
Velocity Obstacles safety layer
  ↓
u_safe = [v_safe, omega_safe]
  ↓
robot dynamics
```

The robot executes only:

```text
u_safe
```

The benchmark also records the safety intervention:

```text
intervention_norm = ||u_safe - u_nom||
```

This measures how much the safety layer changed the original nominal controller command.

---

# Velocity Obstacles Safety Layer

## Concept

Velocity Obstacles are based on the idea that some robot velocities will lead to collision in the near future.

The safety layer checks whether the nominal command:

```text
u_nom = [v_nom, omega_nom]
```

is safe over a short prediction horizon.

If the nominal command is safe:

```text
u_safe = u_nom
```

If the nominal command may lead to collision, the safety layer searches for a safer velocity:

```text
u_safe = closest safe velocity to u_nom
```

---

## Mathematical Idea

The simplified optimization idea is:

```text
minimize ||u - u_nom||²
subject to predicted_collision(u) = False
```

In words:

```text
Choose the safe velocity closest to what the nominal controller wanted.
```

This makes the safety layer a **velocity-level safety filter**.

---

## Prediction Horizon

The safety layer simulates candidate controls over a short future horizon.

For each candidate velocity:

```text
u = [v, omega]
```

the robot is rolled out forward using the unicycle model.

If the predicted trajectory violates the safety boundary, that velocity is rejected.

---

## Collision Cone Interpretation

Velocity Obstacles can also be understood using the collision cone idea.

If a relative velocity points the robot toward an obstacle, that velocity lies inside the collision cone and should be avoided.

In this project, instead of deriving the full analytic collision cone, the method uses forward rollout prediction to check whether a candidate velocity is safe.

---

## Strengths of Velocity Obstacles

* Good for local collision avoidance
* Works directly at the velocity command level
* Can handle moving or dynamic obstacle concepts
* Acts as a safety filter without replacing the nominal controller
* Achieved zero collisions in this benchmark

---

## Weaknesses of Velocity Obstacles

* Local method, not a global planner
* Can be conservative
* Can stop progress toward the goal
* Computationally expensive when many velocity candidates are checked
* Needs a good nominal path or planner
* Performance depends strongly on prediction horizon and sampling density

---

# Nominal Controllers

---

## 1. Go-to-Goal Controller

### Concept

The Go-to-Goal controller directly points the robot toward the goal.

It computes:

```text
theta_des = atan2(y_goal - y, x_goal - x)
```

Then:

```text
e_theta = theta_des - theta
```

The controller uses:

```text
v     = v_max cos(e_theta)
omega = k_theta e_theta
```

### Strengths

* Simple
* Fast
* Good baseline
* Works in obstacle-free environments

### Weaknesses

* No global planning
* Does not know how to go around obstacles
* Can get blocked in cluttered spaces
* With a local safety filter, it may stay safe but fail to reach the goal

### Result in This Benchmark

Go-to-Goal never collided, but it also never reached the goal.

This shows:

```text
Go-to-Goal + Velocity Obstacles is safe but not enough for cluttered navigation.
```

The safety layer prevented unsafe velocities, but the nominal controller did not provide a global path around obstacles.

---

## 2. Pure Pursuit Controller

### Concept

Pure Pursuit is a geometric path-following controller.

It selects a lookahead point on the reference path:

```text
p_lookahead
```

Then it computes curvature:

```text
kappa = 2 y_L / L_d²
```

where:

* `y_L` is the lateral position of the lookahead point in the robot frame
* `L_d` is the lookahead distance

The angular velocity is:

```text
omega = v kappa
```

### Strengths

* Simple and effective for path tracking
* Smooth behavior when the path is good
* Common in mobile robotics and autonomous vehicles

### Weaknesses

* Requires a good reference path
* Does not perform obstacle avoidance by itself
* If the path is not obstacle-aware, the safety layer may intervene too much

### Result in This Benchmark

Pure Pursuit remained collision-free in all scenarios, but did not reach the goal.

The Velocity Obstacles layer frequently modified the Pure Pursuit command, preventing collisions but also limiting progress.

---

## 3. PID Tracking Controller

### Concept

PID Tracking uses feedback on tracking error.

The angular correction is based on:

```text
omega = Kp e + Ki integral(e) + Kd derivative(e)
```

where:

* `Kp` reacts to current error
* `Ki` reacts to accumulated error
* `Kd` reacts to error rate

### Strengths

* Simple and widely used
* Useful for low-level control
* Easy to implement
* Good for heading, velocity, altitude, or joint control

### Weaknesses

* Does not solve path planning
* Sensitive to tuning
* Needs a valid reference path
* Can be weak in cluttered navigation

### Result in This Benchmark

PID Tracking did not collide, but also did not reach the goal.

This shows:

```text
PID is a tracking controller, not a planner.
```

It cannot solve a cluttered navigation problem without a good path.

---

## 4. LQR Tracking Controller

### Concept

LQR is an optimal control method for linear systems.

It minimizes:

```text
J = integral( xᵀ Q x + uᵀ R u ) dt
```

where:

* `Q` penalizes tracking error
* `R` penalizes control effort

The optimal law is:

```text
u = -Kx
```

In this project, LQR is used as a path-tracking controller based on lateral error and heading error.

### Strengths

* Strong mathematical foundation
* Balances error and control effort
* Good for linearized tracking problems
* Produces relatively smooth control

### Weaknesses

* Requires a valid linearized model
* Needs a good reference path
* Does not solve global obstacle avoidance
* Can fail if the safety layer dominates its command

### Result in This Benchmark

LQR remained collision-free, but did not reach the goal.

This shows:

```text
LQR can stabilize tracking error,
but it cannot replace global planning.
```

---

## 5. MPC Tracking Controller

### Concept

MPC predicts future robot motion and selects the best control by minimizing a cost.

The general idea is:

```text
minimize tracking error + control effort
subject to robot dynamics
```

In this project, a sampling-based MPC is used.

It samples candidate controls:

```text
(v, omega)
```

Then it simulates future robot motion and selects the command with the lowest cost.

### Strengths

* Predictive
* More flexible than PID or Pure Pursuit
* Can handle constraints
* Strong control framework for robotics

### Weaknesses

* More computationally expensive
* Needs good cost tuning
* Short horizon can get stuck
* Needs a good reference path or global planner

### Result in This Benchmark

MPC succeeded in the easiest scenario:

```text
MPC Tracking + Velocity Obstacles, obstacle radius = 0.12
success = True
collision = False
```

But it failed in harder scenarios.

This means:

```text
MPC + VO works in easier environments,
but requires better global planning or longer horizon for harder ones.
```

---

## 6. RRT Path Follower

### Concept

RRT is a sampling-based global planner.

It grows a tree from the start toward random samples.

Basic RRT step:

```text
q_rand = random sample
q_near = nearest tree node
q_new  = q_near + step_size direction(q_rand - q_near)
```

If the segment is collision-free, the node is added to the tree.

After generating a path, the robot follows it using a path-following controller.

### Strengths

* Provides a global obstacle-aware path
* Works in cluttered environments
* Complements local safety filters very well

### Weaknesses

* Path can be rough
* Not always optimal
* May need smoothing
* Random sampling can produce different paths

### Result in This Benchmark

RRT Path Follower was the best-performing nominal controller.

It succeeded in three scenarios:

```text
radius = 0.12
radius = 0.28
radius = 0.36
```

This confirms the correct architecture:

```text
Global planner
        ↓
Path follower
        ↓
Velocity Obstacles safety layer
        ↓
Safe robot command
```

---

# Benchmark Metrics

| Metric                   | Meaning                                                       |
| ------------------------ | ------------------------------------------------------------- |
| `success`                | Whether the robot reached the goal                            |
| `collision`              | Whether the robot collided or violated the safety boundary    |
| `steps`                  | Number of simulation steps                                    |
| `sim_time_s`             | Simulated time                                                |
| `path_length`            | Executed path length                                          |
| `min_safety_margin`      | Minimum distance to the safety boundary                       |
| `control_smoothness`     | Smoothness of the safe command                                |
| `avg_compute_ms`         | Average computation time per step                             |
| `intervention_count`     | Number of times the safety layer modified the nominal command |
| `avg_intervention_norm`  | Average size of safety correction                             |
| `final_distance_to_goal` | Remaining distance from the goal                              |

---

# Results Summary

There were:

```text
6 controllers × 4 obstacle radii = 24 experiments
```

The Velocity Obstacles safety layer achieved:

```text
0 collisions out of 24 experiments
```

This means it provided strong local safety.

The successful experiments were:

| Controller        | Radius | Success | Collision | Path Length | Min Safety Margin | Avg Compute Time [ms] | Final Distance |
| ----------------- | -----: | ------: | --------: | ----------: | ----------------: | --------------------: | -------------: |
| MPC Tracking      |   0.12 |    True |     False |      13.189 |             0.055 |                21.444 |          0.207 |
| RRT Path Follower |   0.12 |    True |     False |      12.000 |             0.054 |                21.167 |          0.178 |
| RRT Path Follower |   0.28 |    True |     False |      13.247 |             0.153 |                 2.927 |          0.216 |
| RRT Path Follower |   0.36 |    True |     False |      13.350 |             0.079 |                 7.191 |          0.188 |

Therefore:

```text
success rate = 4 / 24 = 16.7%
collision rate = 0 / 24 = 0%
```

---

# Full Result Interpretation

## Safety Performance

The most important result is:

```text
collision = False for all experiments
```

This means the Velocity Obstacles layer successfully rejected unsafe velocity commands.

Compared with APF, this is a stronger safety outcome.

---

## Goal-Reaching Performance

Although the method was safe, most controllers did not reach the goal.

This means:

```text
Velocity Obstacles can prevent collisions,
but they cannot solve global navigation alone.
```

A safety filter can stop unsafe actions, but it does not necessarily create a successful route around obstacles.

---

## Why RRT Path Follower Performed Best

RRT Path Follower performed best because it had a global obstacle-aware path.

The Velocity Obstacles layer only had to make local safety corrections.

This produced the best architecture:

```text
RRT global planner
        ↓
Path follower
        ↓
Velocity Obstacles safety filter
```

This is why RRT Path Follower succeeded in three scenarios.

---

## Why MPC Succeeded Only in the Easy Scenario

MPC Tracking succeeded when the obstacle radius was small:

```text
radius = 0.12
```

In harder scenarios, the local prediction horizon was not enough to solve the global navigation problem.

This shows:

```text
MPC tracking is not the same as global planning.
```

A local MPC controller still needs a good global path when the environment is cluttered.

---

## Why Go-to-Goal Failed

Go-to-Goal directly moves toward the goal.

In a cluttered environment, many direct velocities are unsafe.

The VO safety layer rejects unsafe velocities, so the robot remains safe but cannot find a global way around the obstacles.

---

## Why Pure Pursuit, PID, and LQR Failed

These controllers are mainly tracking controllers.

They need a useful reference path.

If the reference path is not obstacle-aware, the safety layer must intervene too often.

This causes the robot to remain safe but fail to reach the goal.

---

## Computation Time

Velocity Obstacles can be computationally expensive because it samples many candidate velocities and simulates each candidate over a future horizon.

In some cases, computation time was around:

```text
100 ms per control step
```

However, when the nominal command was already safe, computation time became much lower.

For example:

```text
RRT Path Follower, radius = 0.28
avg_compute_ms = 2.927 ms
```

This shows that good nominal planning reduces the burden on the safety layer.

---

# Visual Results

## Animation

<p align="center">
  <img src="results/radius_0_28_animation.gif" width="700">
</p>

The animation shows the behavior of all nominal controllers under the Velocity Obstacles safety layer.

---

## Trajectories for Radius 0.12

<p align="center">
  <img src="results/radius_0_12_trajectories.png" width="700">
</p>

---

## Trajectories for Radius 0.20

<p align="center">
  <img src="results/radius_0_20_trajectories.png" width="700">
</p>

---

## Trajectories for Radius 0.28

<p align="center">
  <img src="results/radius_0_28_trajectories.png" width="700">
</p>

---

## Trajectories for Radius 0.36

<p align="center">
  <img src="results/radius_0_36_trajectories.png" width="700">
</p>

---

## Path Length

<p align="center">
  <img src="results/path_length.png" width="700">
</p>

Path length measures the executed distance. A shorter path is not always better if the robot fails or stays far from the goal.

---

## Minimum Safety Margin

<p align="center">
  <img src="results/min_safety_margin.png" width="700">
</p>

A positive value means the robot remained outside the unsafe boundary.

A negative value would mean safety violation.

In this benchmark, all experiments remained collision-free.

---

## Control Smoothness

<p align="center">
  <img src="results/control_smoothness.png" width="700">
</p>

This shows whether the robot motion was smooth or oscillatory.

---

## Average Compute Time

<p align="center">
  <img src="results/avg_compute_ms.png" width="700">
</p>

This metric is important for real-time robotics.

---

## Intervention Count

<p align="center">
  <img src="results/intervention_count.png" width="700">
</p>

This shows how many times the safety layer modified the nominal controller command.

High intervention count means the safety layer dominated the nominal controller.

Low intervention count usually means the nominal controller already produced safe commands.

---

## Final Distance to Goal

<p align="center">
  <img src="results/final_distance_to_goal.png" width="700">
</p>

This metric shows whether the robot made real progress toward the goal.

---

# Main Lessons

The main lessons from this benchmark are:

1. Velocity Obstacles are strong for local collision avoidance.
2. They achieved zero collisions in this benchmark.
3. A safety layer is not a replacement for global planning.
4. Weak nominal controllers remain safe but fail to reach the goal.
5. RRT Path Follower worked best because it provided a global obstacle-aware path.
6. MPC worked only in the easier scenario because its local horizon was limited.
7. Computation time can be high if many candidate velocities must be checked.
8. Good nominal planning reduces the number of safety interventions.

---

# How to Improve the Results

## 1. Use a Global Planner for All Controllers

The most important improvement is to provide all tracking controllers with a global obstacle-aware path.

Better architecture:

```text
RRT or A*
        ↓
Pure Pursuit / PID / LQR / MPC
        ↓
Velocity Obstacles safety layer
        ↓
robot command
```

This would make the comparison fairer.

---

## 2. Use Analytic Collision Cone

The current implementation checks safety by rollout simulation.

A faster version would use analytic velocity obstacle or collision cone equations.

This could reduce computation time.

---

## 3. Reduce Computational Cost

The computation time can be reduced by:

```text
using fewer velocity samples
shortening the prediction horizon
using adaptive sampling
reusing previous safe commands
using analytic collision checking
```

---

## 4. Add Replanning Trigger

If the safety layer keeps intervening for a long time, the system should trigger replanning.

Example:

```text
if intervention_count is high:
    replan global path
```

This connects local safety with global planning.

---

## 5. Add Escape Behavior

If no safe forward velocity exists, the robot should not only stop.

It can:

```text
rotate away from obstacle
move backward
choose temporary waypoint
trigger global replanning
```

---

## 6. Combine VO With MPC

A stronger future version would combine:

```text
MPC tracking
        +
Velocity Obstacle constraints
```

This creates a predictive controller with explicit velocity safety constraints.

---

# Recommended Next Version

The recommended next version is:

```text
Global RRT path for all controllers
        ↓
Nominal tracking controller
        ↓
Velocity Obstacles safety layer
        ↓
safe command
```

This would test the safety layer more fairly because every controller would start from a valid global path.

---

# Project Structure

```text
python-velocity-obstacles-safety-layer-controller-benchmark/
│
├── main.py
├── README.md
├── requirements.txt
│
└── results/
    ├── benchmark_summary.csv
    ├── radius_0_12_trajectories.png
    ├── radius_0_20_trajectories.png
    ├── radius_0_28_trajectories.png
    ├── radius_0_36_trajectories.png
    ├── radius_0_12_animation.gif
    ├── radius_0_20_animation.gif
    ├── radius_0_28_animation.gif
    ├── radius_0_36_animation.gif
    ├── path_length.png
    ├── min_safety_margin.png
    ├── control_smoothness.png
    ├── avg_compute_ms.png
    ├── intervention_count.png
    ├── final_distance_to_goal.png
    └── trajectory/control CSV files
```

---

# Installation

```bash
git clone https://github.com/sueliman994/Python-Velocity-Obstacles-Safety-Layer-Nominal-Controllers-Benchmark.git
cd Python-Velocity-Obstacles-Safety-Layer-Nominal-Controllers-Benchmark

python3 -m venv .venv
source .venv/bin/activate

pip install -r requirements.txt
```

---

# Run

```bash
source .venv/bin/activate
python main.py
```

---

# Open Results

```bash
xdg-open results/radius_0_28_animation.gif
xdg-open results/radius_0_28_trajectories.png
xdg-open results/benchmark_summary.csv
xdg-open results/intervention_count.png
xdg-open results/min_safety_margin.png
xdg-open results/avg_compute_ms.png
```

---

# Conclusion

This project shows that the Velocity Obstacles safety layer is highly effective at preventing collisions, achieving:

```text
0 collisions out of 24 experiments
```

However, it also shows that local safety is not enough for global navigation.

The best results came from:

```text
RRT Path Follower + Velocity Obstacles Safety Layer
```

because RRT provided a global obstacle-aware path, and Velocity Obstacles provided local velocity-level safety.

The main conclusion is:

```text
A complete robot navigation system needs global planning, nominal tracking, and local safety filtering.
```

---

## Author

sueliman Diabat
