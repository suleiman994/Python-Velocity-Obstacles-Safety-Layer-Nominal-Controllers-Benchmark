import os
import time
import math
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from scipy.linalg import solve_continuous_are


# ============================================================
# Utilities
# ============================================================

def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def norm(x):
    return float(np.linalg.norm(x))


def path_length(points):
    if len(points) < 2:
        return 0.0
    pts = np.array(points)
    return float(np.sum(np.linalg.norm(np.diff(pts[:, :2], axis=0), axis=1)))


def nearest_path_index(pos, path):
    path = np.array(path)
    d = np.linalg.norm(path[:, :2] - pos[:2], axis=1)
    return int(np.argmin(d))


# ============================================================
# Environment
# ============================================================

class CircleObstacle:
    def __init__(self, center, radius):
        self.center = np.array(center, dtype=float)
        self.radius = float(radius)


class MobileRobotEnv:
    """
    Unicycle robot:
        x_dot     = v cos(theta)
        y_dot     = v sin(theta)
        theta_dot = omega
    """

    def __init__(self, obstacle_radius=0.20):
        self.dt = 0.08
        self.max_steps = 850

        self.bounds = [-5.2, 5.2, -4.2, 4.2]

        self.start = np.array([-4.4, -3.4, 0.0], dtype=float)
        self.goal = np.array([4.4, 3.4], dtype=float)
        self.goal_tolerance = 0.22

        self.robot_radius = 0.16
        self.safe_margin = 0.12

        self.v_max = 0.75
        self.v_min = -0.10
        self.w_max = 1.8

        # 10 static obstacles. Radius changes by scenario.
        centers = [
            (-3.2, -1.7),
            (-2.5,  0.4),
            (-1.6, -0.8),
            (-0.8,  1.1),
            ( 0.1, -1.4),
            ( 0.9,  0.3),
            ( 1.7, -0.7),
            ( 2.5,  1.0),
            (-2.8,  2.2),
            ( 2.9,  2.2),
        ]

        self.obstacles = [
            CircleObstacle(c, obstacle_radius) for c in centers
        ]

        self.reference_path = self.make_reference_path()

    def reset(self):
        return self.start.copy()

    def step(self, state, control):
        x, y, th = state
        v, w = control

        v = clamp(float(v), self.v_min, self.v_max)
        w = clamp(float(w), -self.w_max, self.w_max)

        x_next = x + v * math.cos(th) * self.dt
        y_next = y + v * math.sin(th) * self.dt
        th_next = wrap_angle(th + w * self.dt)

        return np.array([x_next, y_next, th_next], dtype=float)

    def reached_goal(self, state):
        return norm(state[:2] - self.goal) <= self.goal_tolerance

    def collision_margin(self, pos):
        min_margin = float("inf")

        for obs in self.obstacles:
            required = obs.radius + self.robot_radius + self.safe_margin
            margin = norm(pos - obs.center) - required
            min_margin = min(min_margin, margin)

        xmin, xmax, ymin, ymax = self.bounds
        wall_margin = min(
            pos[0] - xmin,
            xmax - pos[0],
            pos[1] - ymin,
            ymax - pos[1],
        )

        return min(min_margin, wall_margin)

    def is_collision(self, state):
        return self.collision_margin(state[:2]) < 0.0

    def make_reference_path(self):
        """
        A smooth high-level path used by path-following controllers.
        It is not a safety method. The APF layer still performs obstacle avoidance.
        """
        waypoints = np.array([
            self.start[:2],
            [-4.0, -1.2],
            [-3.0,  1.3],
            [-1.5,  3.1],
            [ 0.8,  3.2],
            [ 2.7,  2.7],
            self.goal,
        ], dtype=float)

        dense = []
        for i in range(len(waypoints) - 1):
            a = waypoints[i]
            b = waypoints[i + 1]
            dist = norm(b - a)
            n = max(2, int(dist / 0.08))
            for j in range(n):
                s = j / n
                p = (1 - s) * a + s * b
                dense.append(p)

        dense.append(waypoints[-1])
        return np.array(dense, dtype=float)


# ============================================================
# Nominal Controllers
# ============================================================

class NominalController:
    def __init__(self, name):
        self.name = name

    def reset(self, env):
        pass

    def control(self, state, env):
        raise NotImplementedError


class GoToGoalController(NominalController):
    def __init__(self):
        super().__init__("Go-to-Goal")

    def control(self, state, env):
        pos = state[:2]
        th = state[2]

        direction = env.goal - pos
        desired = math.atan2(direction[1], direction[0])
        e_th = wrap_angle(desired - th)

        v = 0.55 * max(0.0, math.cos(e_th))
        w = 2.0 * e_th

        return np.array([
            clamp(v, 0.0, env.v_max),
            clamp(w, -env.w_max, env.w_max)
        ])


class PurePursuitController(NominalController):
    def __init__(self, lookahead=0.55):
        super().__init__("Pure Pursuit")
        self.lookahead = lookahead

    def find_target(self, state, path):
        pos = state[:2]
        idx = nearest_path_index(pos, path)

        for j in range(idx, len(path)):
            if norm(path[j] - pos) >= self.lookahead:
                return path[j]

        return path[-1]

    def control(self, state, env):
        pos = state[:2]
        th = state[2]

        target = self.find_target(state, env.reference_path)
        dx, dy = target - pos

        # transform target to robot frame
        x_r = math.cos(th) * dx + math.sin(th) * dy
        y_r = -math.sin(th) * dx + math.cos(th) * dy

        Ld = max(0.1, math.sqrt(x_r ** 2 + y_r ** 2))
        curvature = 2.0 * y_r / (Ld ** 2)

        v = 0.55
        w = v * curvature

        return np.array([
            clamp(v, 0.0, env.v_max),
            clamp(w, -env.w_max, env.w_max)
        ])


class PIDTrackingController(NominalController):
    """
    Path tracking with PID-like angular correction.
    State errors:
        heading error
        cross-track error
    """

    def __init__(self):
        super().__init__("PID Tracking")
        self.prev_heading_error = 0.0
        self.int_heading_error = 0.0

        self.kp = 2.1
        self.ki = 0.02
        self.kd = 0.25
        self.k_cte = 0.9

    def reset(self, env):
        self.prev_heading_error = 0.0
        self.int_heading_error = 0.0

    def control(self, state, env):
        pos = state[:2]
        th = state[2]

        idx = nearest_path_index(pos, env.reference_path)
        idx2 = min(len(env.reference_path) - 1, idx + 5)

        target = env.reference_path[idx2]
        direction = target - pos
        desired = math.atan2(direction[1], direction[0])

        heading_error = wrap_angle(desired - th)

        self.int_heading_error += heading_error * env.dt
        d_error = (heading_error - self.prev_heading_error) / env.dt
        self.prev_heading_error = heading_error

        # approximate cross-track error to path point
        cte = norm(pos - env.reference_path[idx])

        w = (
            self.kp * heading_error
            + self.ki * self.int_heading_error
            + self.kd * d_error
            + self.k_cte * math.sin(heading_error) * cte
        )

        v = 0.52 * max(0.0, math.cos(heading_error))

        return np.array([
            clamp(v, 0.0, env.v_max),
            clamp(w, -env.w_max, env.w_max)
        ])


class LQRTrackingController(NominalController):
    """
    LQR-style path tracking for lateral and heading error.
    Linearized model:
        e_y_dot     = v_ref * e_theta
        e_theta_dot = omega
    """

    def __init__(self):
        super().__init__("LQR Tracking")
        self.v_ref = 0.50
        self.K = None

    def reset(self, env):
        A = np.array([
            [0.0, self.v_ref],
            [0.0, 0.0]
        ])
        B = np.array([
            [0.0],
            [1.0]
        ])

        Q = np.diag([8.0, 4.0])
        R = np.array([[0.8]])

        P = solve_continuous_are(A, B, Q, R)
        self.K = np.linalg.inv(R) @ B.T @ P

    def control(self, state, env):
        pos = state[:2]
        th = state[2]

        idx = nearest_path_index(pos, env.reference_path)
        idx2 = min(len(env.reference_path) - 1, idx + 4)

        p_ref = env.reference_path[idx]
        p_next = env.reference_path[idx2]

        path_heading = math.atan2(
            p_next[1] - p_ref[1],
            p_next[0] - p_ref[0]
        )

        dx, dy = pos - p_ref

        # lateral error in path frame
        e_y = -math.sin(path_heading) * dx + math.cos(path_heading) * dy
        e_th = wrap_angle(th - path_heading)

        e = np.array([e_y, e_th])
        w = -float(self.K @ e.reshape(-1, 1))

        # longitudinal progress
        v = self.v_ref * max(0.0, math.cos(e_th))

        return np.array([
            clamp(v, 0.0, env.v_max),
            clamp(w, -env.w_max, env.w_max)
        ])


class MPCTrackingController(NominalController):
    """
    Sampling MPC tracking controller.
    It samples candidate controls and chooses the one with minimum tracking cost.
    """

    def __init__(self):
        super().__init__("MPC Tracking")
        self.horizon = 10
        self.v_samples = np.linspace(0.0, 0.70, 6)
        self.w_samples = np.linspace(-1.6, 1.6, 15)

    def local_target(self, state, env):
        pos = state[:2]
        idx = nearest_path_index(pos, env.reference_path)
        idx2 = min(len(env.reference_path) - 1, idx + 12)
        return env.reference_path[idx2]

    def predict_cost(self, state, u, env, target):
        s = state.copy()
        cost = 0.0

        for _ in range(self.horizon):
            s = env.step(s, u)
            pos = s[:2]

            d_goal = norm(pos - target)
            idx = nearest_path_index(pos, env.reference_path)
            d_path = norm(pos - env.reference_path[idx])

            cost += 6.0 * d_goal ** 2 + 3.0 * d_path ** 2
            cost += 0.08 * (u[0] ** 2 + u[1] ** 2)

        return cost

    def control(self, state, env):
        target = self.local_target(state, env)

        best_u = np.array([0.0, 0.0])
        best_cost = float("inf")

        for v in self.v_samples:
            for w in self.w_samples:
                u = np.array([v, w])
                cost = self.predict_cost(state, u, env, target)

                if cost < best_cost:
                    best_cost = cost
                    best_u = u

        return best_u


# ============================================================
# RRT Path Follower
# ============================================================

def segment_collision_free(p1, p2, env, extra=0.05):
    p1 = np.array(p1)
    p2 = np.array(p2)

    d = norm(p2 - p1)
    n = max(2, int(d / 0.05))

    for i in range(n + 1):
        s = i / n
        p = (1 - s) * p1 + s * p2

        for obs in env.obstacles:
            required = obs.radius + env.robot_radius + env.safe_margin + extra
            if norm(p - obs.center) < required:
                return False

        xmin, xmax, ymin, ymax = env.bounds
        if not (xmin <= p[0] <= xmax and ymin <= p[1] <= ymax):
            return False

    return True


def rrt_plan(env, max_iter=2500, step_size=0.35, goal_rate=0.20):
    rng = np.random.default_rng(5)

    start = env.start[:2]
    goal = env.goal

    nodes = [start.copy()]
    parents = [None]

    xmin, xmax, ymin, ymax = env.bounds

    for _ in range(max_iter):
        if rng.random() < goal_rate:
            q_rand = goal.copy()
        else:
            q_rand = np.array([
                rng.uniform(xmin, xmax),
                rng.uniform(ymin, ymax)
            ])

        pts = np.array(nodes)
        idx = int(np.argmin(np.linalg.norm(pts - q_rand, axis=1)))
        q_near = nodes[idx]

        direction = q_rand - q_near
        d = norm(direction)

        if d < 1e-9:
            continue

        q_new = q_near + step_size * direction / d

        if not segment_collision_free(q_near, q_new, env):
            continue

        nodes.append(q_new)
        parents.append(idx)

        if norm(q_new - goal) < step_size:
            if segment_collision_free(q_new, goal, env):
                nodes.append(goal.copy())
                parents.append(len(nodes) - 2)
                break

    if norm(nodes[-1] - goal) > step_size:
        return env.reference_path

    path = []
    idx = len(nodes) - 1

    while idx is not None:
        path.append(nodes[idx])
        idx = parents[idx]

    path.reverse()
    return np.array(path)


class RRTPathFollowerController(PurePursuitController):
    def __init__(self):
        super().__init__(lookahead=0.55)
        self.name = "RRT Path Follower"
        self.rrt_path = None

    def reset(self, env):
        raw_path = rrt_plan(env)

        dense = []
        for i in range(len(raw_path) - 1):
            a = raw_path[i]
            b = raw_path[i + 1]
            d = norm(b - a)
            n = max(2, int(d / 0.08))
            for j in range(n):
                s = j / n
                dense.append((1 - s) * a + s * b)
        dense.append(raw_path[-1])

        self.rrt_path = np.array(dense)

    def control(self, state, env):
        if self.rrt_path is None:
            self.reset(env)

        pos = state[:2]
        th = state[2]

        target = self.find_target(state, self.rrt_path)
        dx, dy = target - pos

        x_r = math.cos(th) * dx + math.sin(th) * dy
        y_r = -math.sin(th) * dx + math.cos(th) * dy

        Ld = max(0.1, math.sqrt(x_r ** 2 + y_r ** 2))
        curvature = 2.0 * y_r / (Ld ** 2)

        v = 0.55
        w = v * curvature

        return np.array([
            clamp(v, 0.0, env.v_max),
            clamp(w, -env.w_max, env.w_max)
        ])


# ============================================================
# Velocity Obstacles Safety Layer
# ============================================================

class APFSafetyLayer:
    """
    This is not the nominal controller.
    It modifies u_nom using repulsive obstacle forces.

    Pipeline:
        u_nom  = nominal controller output
        u_safe = APF safety correction applied to u_nom
    """

    def __init__(self):
        self.name = "Velocity Obstacles Safety Layer"

        self.k_rep = 1.25
        self.influence_distance = 1.25

        self.k_heading = 2.2
        self.max_rep_norm = 2.0

    def filter(self, state, u_nom, env):
        pos = state[:2]
        th = state[2]

        v_nom, w_nom = u_nom

        # nominal velocity vector in world frame
        nominal_vec = np.array([
            v_nom * math.cos(th),
            v_nom * math.sin(th)
        ])

        rep_vec = np.zeros(2)

        for obs in env.obstacles:
            diff = pos - obs.center
            center_dist = norm(diff)

            boundary_dist = center_dist - (
                obs.radius + env.robot_radius + env.safe_margin
            )

            if boundary_dist < self.influence_distance:
                d = max(boundary_dist, 0.05)
                direction = diff / (center_dist + 1e-9)

                mag = self.k_rep * (
                    (1.0 / d) - (1.0 / self.influence_distance)
                ) * (1.0 / (d ** 2))

                rep_vec += mag * direction

        rep_norm = norm(rep_vec)
        if rep_norm > self.max_rep_norm:
            rep_vec = self.max_rep_norm * rep_vec / rep_norm

        safe_vec = nominal_vec + rep_vec

        if norm(safe_vec) < 1e-6:
            return np.array([0.0, 0.0]), 0.0

        desired_heading = math.atan2(safe_vec[1], safe_vec[0])
        heading_error = wrap_angle(desired_heading - th)

        # reduce speed if the safety layer asks for a sharp turn
        v_safe = min(env.v_max, norm(safe_vec)) * max(0.0, math.cos(heading_error))
        w_safe = w_nom + self.k_heading * heading_error

        u_safe = np.array([
            clamp(v_safe, 0.0, env.v_max),
            clamp(w_safe, -env.w_max, env.w_max)
        ])

        intervention = norm(u_safe - u_nom)
        return u_safe, intervention



# ============================================================
# Velocity Obstacles / Collision Cone Safety Layer
# ============================================================

class VelocityObstacleSafetyLayer:
    """
    Velocity Obstacle Safety Layer.

    This layer does not replace the nominal controller.
    It receives u_nom = [v_nom, omega_nom] from the nominal controller
    and selects the closest safe control command.

    Pipeline:
        u_nom  = nominal controller output
        u_safe = closest velocity command that avoids predicted collision

    Main idea:
        If the nominal velocity may lead to collision within a short horizon,
        choose another velocity from a sampled control set.
    """

    def __init__(self):
        self.name = "Velocity Obstacles Safety Layer"

        # Prediction horizon for collision checking
        self.horizon_s = 1.8

        # Extra clearance required beyond the collision boundary
        self.clearance_buffer = 0.04

        # Sampling around the nominal command
        self.v_grid = np.linspace(0.0, 0.75, 9)
        self.w_offsets = np.linspace(-1.8, 1.8, 19)

        # Cost weights
        self.w_nominal = 4.0
        self.w_goal = 1.2
        self.w_turn = 0.08
        self.w_clearance = 0.20

    def rollout_min_margin(self, state, u, env):
        """
        Simulate the robot forward using a constant control u.
        Return the minimum predicted safety margin.
        """
        s = state.copy()
        min_margin = float("inf")

        steps = max(1, int(self.horizon_s / env.dt))

        for _ in range(steps):
            s = env.step(s, u)
            margin = env.collision_margin(s[:2])
            min_margin = min(min_margin, margin)

        return min_margin

    def is_safe_velocity(self, state, u, env):
        """
        A velocity is safe if the predicted minimum margin stays above buffer.
        """
        return self.rollout_min_margin(state, u, env) > self.clearance_buffer

    def emergency_turn(self, state, u_nom, env):
        """
        Fallback behavior if no sampled velocity is safe.
        Stop forward motion and rotate away from the nearest obstacle.
        """
        pos = state[:2]
        th = state[2]

        nearest_obs = None
        nearest_dist = float("inf")

        for obs in env.obstacles:
            d = norm(pos - obs.center)
            if d < nearest_dist:
                nearest_dist = d
                nearest_obs = obs

        if nearest_obs is None:
            return np.array([0.0, clamp(u_nom[1], -env.w_max, env.w_max)])

        away_vec = pos - nearest_obs.center
        desired_heading = math.atan2(away_vec[1], away_vec[0])
        heading_error = wrap_angle(desired_heading - th)

        v_safe = 0.0
        w_safe = clamp(2.2 * heading_error, -env.w_max, env.w_max)

        return np.array([v_safe, w_safe])

    def filter(self, state, u_nom, env):
        """
        Select the closest predicted-safe velocity to u_nom.
        """
        u_nom = np.array(u_nom, dtype=float)

        # If nominal command is already safe, keep it.
        if self.is_safe_velocity(state, u_nom, env):
            return u_nom, 0.0

        current_goal_dist = norm(state[:2] - env.goal)

        candidates = []

        v_nom = float(u_nom[0])
        w_nom = float(u_nom[1])

        # Candidate set:
        # 1. grid velocities
        # 2. angular velocities around nominal omega
        # 3. include stop and rotate
        v_candidates = list(self.v_grid)
        v_candidates += [v_nom, 0.75 * v_nom, 0.5 * v_nom, 0.25 * v_nom, 0.0]

        w_candidates = []
        for dw in self.w_offsets:
            w_candidates.append(clamp(w_nom + dw, -env.w_max, env.w_max))

        w_candidates += [0.0, -env.w_max, env.w_max]

        # remove duplicates approximately
        v_candidates = sorted(set([round(float(v), 3) for v in v_candidates]))
        w_candidates = sorted(set([round(float(w), 3) for w in w_candidates]))

        for v in v_candidates:
            for w in w_candidates:
                candidates.append(np.array([v, w], dtype=float))

        best_u = None
        best_cost = float("inf")

        for u in candidates:
            min_margin = self.rollout_min_margin(state, u, env)

            if min_margin <= self.clearance_buffer:
                continue

            s_next = env.step(state, u)
            next_goal_dist = norm(s_next[:2] - env.goal)
            progress = current_goal_dist - next_goal_dist

            nominal_cost = self.w_nominal * norm(u - u_nom) ** 2
            goal_cost = self.w_goal * next_goal_dist
            turn_cost = self.w_turn * abs(u[1])
            clearance_cost = self.w_clearance / (min_margin + 1e-3)

            # progress is rewarded, so subtract it
            cost = nominal_cost + goal_cost + turn_cost + clearance_cost - 2.0 * progress

            if cost < best_cost:
                best_cost = cost
                best_u = u

        if best_u is None:
            best_u = self.emergency_turn(state, u_nom, env)

        intervention = norm(best_u - u_nom)
        return best_u, intervention


# ============================================================
# Simulation
# ============================================================

def run_trial(controller, env, safety_layer):
    controller.reset(env)

    state = env.reset()

    trajectory = []
    controls = []

    success = False
    collision = False

    min_margin = float("inf")
    total_compute_time = 0.0

    intervention_count = 0
    intervention_sum = 0.0

    for k in range(env.max_steps):
        t = k * env.dt

        start_time = time.time()

        u_nom = controller.control(state, env)
        u_safe, intervention = safety_layer.filter(state, u_nom, env)

        compute_time = time.time() - start_time
        total_compute_time += compute_time

        if intervention > 1e-3:
            intervention_count += 1
            intervention_sum += intervention

        state = env.step(state, u_safe)

        margin = env.collision_margin(state[:2])
        min_margin = min(min_margin, margin)

        trajectory.append([
            state[0],
            state[1],
            state[2],
            t,
            margin,
            intervention,
            u_nom[0],
            u_nom[1],
            u_safe[0],
            u_safe[1],
            compute_time,
        ])

        controls.append([
            t,
            u_nom[0],
            u_nom[1],
            u_safe[0],
            u_safe[1],
            intervention,
        ])

        if env.is_collision(state):
            collision = True
            break

        if env.reached_goal(state):
            success = True
            break

    traj = np.array(trajectory)
    ctrl = np.array(controls)

    executed_path = path_length(traj[:, :3]) if len(traj) > 1 else 0.0

    if len(ctrl) > 1:
        du = np.diff(ctrl[:, 3:5], axis=0)
        smoothness = float(np.sum(np.linalg.norm(du, axis=1) ** 2))
    else:
        smoothness = 0.0

    avg_compute_ms = 1000.0 * total_compute_time / max(1, len(traj))
    avg_intervention = intervention_sum / max(1, intervention_count)

    metrics = {
        "controller": controller.name,
        "safety_layer": safety_layer.name,
        "obstacle_radius": env.obstacles[0].radius,
        "success": success,
        "collision": collision,
        "steps": len(traj),
        "sim_time_s": len(traj) * env.dt,
        "path_length": executed_path,
        "min_safety_margin": min_margin,
        "control_smoothness": smoothness,
        "avg_compute_ms": avg_compute_ms,
        "intervention_count": intervention_count,
        "avg_intervention_norm": avg_intervention,
        "final_distance_to_goal": norm(state[:2] - env.goal),
    }

    return metrics, traj, ctrl


# ============================================================
# Plots
# ============================================================

def draw_environment(ax, env):
    xmin, xmax, ymin, ymax = env.bounds
    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal")
    ax.grid(True)

    ax.scatter(env.start[0], env.start[1], marker="o", s=80, label="start")
    ax.scatter(env.goal[0], env.goal[1], marker="x", s=100, label="goal")

    for obs in env.obstacles:
        # physical obstacle
        circ = plt.Circle(
            obs.center,
            obs.radius,
            fill=True,
            alpha=0.25,
            linewidth=1.0,
        )
        ax.add_patch(circ)

        # safety boundary
        safe_r = obs.radius + env.robot_radius + env.safe_margin
        safe = plt.Circle(
            obs.center,
            safe_r,
            fill=False,
            linestyle="--",
            linewidth=1.0,
        )
        ax.add_patch(safe)


def safe_filename(name):
    return name.lower().replace(" ", "_").replace("-", "_").replace("/", "_")


def save_scenario_plots(env, scenario_name, results_dict, output_dir):
    os.makedirs(output_dir, exist_ok=True)

    fig, ax = plt.subplots(figsize=(9, 8))
    draw_environment(ax, env)

    for controller_name, data in results_dict.items():
        traj = data["trajectory"]
        if len(traj) > 0:
            ax.plot(traj[:, 0], traj[:, 1], linewidth=2, label=controller_name)

    ax.set_title(f"Velocity Obstacles Safety Layer Benchmark - {scenario_name}")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(output_dir, f"{scenario_name}_trajectories.png"), dpi=300)
    plt.close(fig)

    # Animation
    fig, ax = plt.subplots(figsize=(9, 8))
    draw_environment(ax, env)

    lines = {}
    points = {}

    for controller_name in results_dict.keys():
        line, = ax.plot([], [], linewidth=2, label=controller_name)
        point, = ax.plot([], [], "o", markersize=5)
        lines[controller_name] = line
        points[controller_name] = point

    ax.set_title(f"Velocity Obstacles Safety Layer Animation - {scenario_name}")
    ax.legend(fontsize=8)

    max_len = max(len(v["trajectory"]) for v in results_dict.values())

    def update(frame):
        artists = []
        for controller_name, data in results_dict.items():
            traj = data["trajectory"]
            if len(traj) == 0:
                continue
            idx = min(frame, len(traj) - 1)
            lines[controller_name].set_data(traj[:idx + 1, 0], traj[:idx + 1, 1])
            points[controller_name].set_data([traj[idx, 0]], [traj[idx, 1]])
            artists.extend([lines[controller_name], points[controller_name]])
        return artists

    anim = FuncAnimation(fig, update, frames=max_len, interval=40, blit=True)
    anim.save(os.path.join(output_dir, f"{scenario_name}_animation.gif"), writer=PillowWriter(fps=25))
    plt.close(fig)


def save_global_metric_plots(summary_df, output_dir):
    metrics = [
        "path_length",
        "min_safety_margin",
        "control_smoothness",
        "avg_compute_ms",
        "intervention_count",
        "final_distance_to_goal",
    ]

    for metric in metrics:
        fig, ax = plt.subplots(figsize=(12, 6))

        labels = []
        values = []

        for _, row in summary_df.iterrows():
            labels.append(f"{row['controller']}\nr={row['obstacle_radius']}")
            values.append(row[metric])

        ax.bar(labels, values)
        ax.set_title(metric)
        ax.set_ylabel(metric)
        ax.tick_params(axis="x", rotation=80)
        fig.tight_layout()
        fig.savefig(os.path.join(output_dir, f"{metric}.png"), dpi=300)
        plt.close(fig)


# ============================================================
# Main
# ============================================================

def main():
    output_dir = "results"
    os.makedirs(output_dir, exist_ok=True)

    controllers = [
        GoToGoalController(),
        PurePursuitController(),
        PIDTrackingController(),
        LQRTrackingController(),
        MPCTrackingController(),
        RRTPathFollowerController(),
    ]

    # 10 obstacles are fixed. Radius increases to make the environment harder.
    obstacle_radii = [0.12, 0.20, 0.28, 0.36]

    safety_layer = VelocityObstacleSafetyLayer()

    all_metrics = []

    print("\n========== Velocity Obstacles Safety Layer + Nominal Controllers Benchmark ==========")
    print("Nominal controllers:")
    for c in controllers:
        print(f" - {c.name}")
    print("\nSafety layer:")
    print(f" - {safety_layer.name}")
    print("\nObstacle scenarios:")
    print(obstacle_radii)

    for radius in obstacle_radii:
        env = MobileRobotEnv(obstacle_radius=radius)
        scenario_name = f"radius_{radius:.2f}".replace(".", "_")

        scenario_results = {}

        print(f"\n========== Scenario: obstacle radius = {radius:.2f} ==========")

        for controller in controllers:
            print(f"\nRunning controller: {controller.name}")

            metrics, traj, ctrl = run_trial(controller, env, safety_layer)
            all_metrics.append(metrics)

            scenario_results[controller.name] = {
                "metrics": metrics,
                "trajectory": traj,
                "controls": ctrl,
            }

            print(f"Success: {metrics['success']}")
            print(f"Collision: {metrics['collision']}")
            print(f"Steps: {metrics['steps']}")
            print(f"Path length: {metrics['path_length']:.3f}")
            print(f"Min safety margin: {metrics['min_safety_margin']:.3f}")
            print(f"Control smoothness: {metrics['control_smoothness']:.3f}")
            print(f"Interventions: {metrics['intervention_count']}")
            print(f"Final distance: {metrics['final_distance_to_goal']:.3f}")

            c_name = safe_filename(controller.name)
            pd.DataFrame(
                traj,
                columns=[
                    "x",
                    "y",
                    "theta",
                    "t",
                    "safety_margin",
                    "intervention_norm",
                    "v_nom",
                    "omega_nom",
                    "v_safe",
                    "omega_safe",
                    "compute_time",
                ],
            ).to_csv(
                os.path.join(output_dir, f"{scenario_name}_{c_name}_trajectory.csv"),
                index=False,
            )

            pd.DataFrame(
                ctrl,
                columns=[
                    "t",
                    "v_nom",
                    "omega_nom",
                    "v_safe",
                    "omega_safe",
                    "intervention_norm",
                ],
            ).to_csv(
                os.path.join(output_dir, f"{scenario_name}_{c_name}_controls.csv"),
                index=False,
            )

        save_scenario_plots(env, scenario_name, scenario_results, output_dir)

    summary = pd.DataFrame(all_metrics)
    summary.to_csv(os.path.join(output_dir, "benchmark_summary.csv"), index=False)

    save_global_metric_plots(summary, output_dir)

    print("\n========== Finished ==========")
    print("Saved:")
    print("results/benchmark_summary.csv")
    print("results/radius_0_12_trajectories.png")
    print("results/radius_0_20_trajectories.png")
    print("results/radius_0_28_trajectories.png")
    print("results/radius_0_36_trajectories.png")
    print("results/radius_0_28_animation.gif")
    print("results/path_length.png")
    print("results/min_safety_margin.png")
    print("results/intervention_count.png")


if __name__ == "__main__":
    main()
