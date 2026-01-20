import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import numpy as np
from scipy.optimize import minimize, linear_sum_assignment
import math
import time

def euler_from_quaternion(x, y, z, w):
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    return math.atan2(t3, t4)

class SwarmFinalReport(Node):
    def __init__(self):
        super().__init__('swarm_final_report')
        
        # --- 1. SHAPES ---
        # Triangle side length approx 2.0m
        h = math.sqrt(3) / 2.0 * 2.0
        self.SHAPE_TRIANGLE = np.array([
            [1.0, 0.0], [-0.5, h/2.0], [-0.5, -h/2.0]
        ])
        
        # Vertical Line spacing 1.2m
        self.SHAPE_VERTICAL = np.array([
            [0.0, 1.2], [0.0, 0.0], [0.0, -1.2]
        ])

        # Horizontal Line spacing 1.2m (ADDED THIS)
        self.SHAPE_HORIZONTAL = np.array([
            [1.2, 0.0], [0.0, 0.0], [-1.2, 0.0]
        ])

        # --- 2. MISSION ---
        # Define the sequence of formations
        self.MISSION = [
            {'goal': np.array([0.0, 0.0]), 'shape': self.SHAPE_TRIANGLE,   'name': "TRIANGLE",        'rigid': False},
            {'goal': np.array([0.0, 0.0]), 'shape': self.SHAPE_VERTICAL,   'name': "VERTICAL LINE",   'rigid': True},
            {'goal': np.array([0.0, 0.0]), 'shape': self.SHAPE_HORIZONTAL, 'name': "HORIZONTAL LINE", 'rigid': True}
        ]
        self.mission_idx = 0
        self.load_mission(0)
        
        # --- 3. SETTINGS ---
        self.SAFE_BOUNDS = 4.5         # Stay within 4.5m box
        self.OBS_DETECT_DIST = 0.6     # Detection range for avoidance
        self.OBS_GAIN = 1.5            # Strength of avoidance force
        
        self.WAIT_TIME = 5.0           # Time to hold formation before switching
        self.TIMEOUT_LIMIT = 60.0      # Max time allowed per formation
        self.SUCCESS_TOLERANCE = 0.02  # 2cm error tolerance
        
        self.formation_achieved = False
        self.hold_start_time = 0
        
        # --- 4. STATE ---
        self.n_robots = 3
        self.positions = np.zeros((3, 2)) 
        self.yaws = np.zeros(3)
        self.robot_active = [False, False, False]
        self.obs_vectors = {1: [0.0, 0.0], 2: [0.0, 0.0], 3: [0.0, 0.0]}
        # Optimization state: [tx, ty, theta, scale]
        self.opt_state = np.array([0.0, 0.0, 0.0, 1.0]) 

        # Publishers and Subscribers
        self.vel_pubs = {}
        for i in range(1, 4):
            self.create_subscription(Odometry, f'/tb{i}/odom', lambda m, i=i: self.cb_odom(m, i), 10)
            self.create_subscription(LaserScan, f'/tb{i}/scan', lambda m, i=i: self.cb_scan(m, i), 10)
            self.vel_pubs[i] = self.create_publisher(Twist, f'/tb{i}/cmd_vel', 10)

        # Control Loop (5Hz)
        self.create_timer(0.2, self.control_loop)
        self.get_logger().info(f"MISSION STARTED: {self.MISSION[0]['name']} (Logs will appear upon completion)")

    def load_mission(self, idx):
        self.CURRENT_GOAL = self.MISSION[idx]['goal']
        self.F0 = self.MISSION[idx]['shape']
        self.IS_RIGID = self.MISSION[idx]['rigid']
        self.mission_start_time = time.time()
        self.formation_achieved = False
        # Reset optimization guess
        self.opt_state = np.array([self.CURRENT_GOAL[0], self.CURRENT_GOAL[1], 0.0, 1.0])

    def cb_odom(self, msg, idx):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        idx_zero = idx - 1 
        self.positions[idx_zero, 0] = p.x
        self.positions[idx_zero, 1] = p.y
        self.yaws[idx_zero] = euler_from_quaternion(q.x, q.y, q.z, q.w)
        self.robot_active[idx_zero] = True

    def cb_scan(self, msg, idx):
        ranges = np.array(msg.ranges)
        # Filter for close obstacles
        valid_mask = (ranges > 0.05) & (ranges < self.OBS_DETECT_DIST)
        if np.any(valid_mask):
            local_min = np.min(ranges[valid_mask])
            min_idx = np.where(ranges == local_min)[0][0]
            angle_rad = msg.angle_min + min_idx * msg.angle_increment
            # Create a simple repulsion vector
            self.obs_vectors[idx] = [local_min * math.cos(angle_rad), local_min * math.sin(angle_rad)]
        else:
            self.obs_vectors[idx] = [0.0, 0.0]

    # --- SCP SOLVER (Optimization) ---
    def solve_optimal_formation(self):
        if self.IS_RIGID:
            # If rigid, strictly enforce goal center and no rotation/scaling
            return np.array([self.CURRENT_GOAL[0], self.CURRENT_GOAL[1], 0.0, 1.0])

        def objective(vars):
            tx, ty, theta, s = vars
            # Minimize distance from desired center + deviation from scale=1.0
            dist_cost = (tx - self.CURRENT_GOAL[0])**2 + (ty - self.CURRENT_GOAL[1])**2
            scale_cost = (s - 1.0)**2
            return 1.0 * dist_cost + 10.0 * scale_cost

        def constraint_bounds(vars):
            # Ensure robots stay within the room (SAFE_BOUNDS)
            tx, ty, theta, s = vars
            R = np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
            transformed_verts = (s * self.F0 @ R.T) + np.array([tx, ty])
            violations = []
            for v in transformed_verts:
                violations.append(self.SAFE_BOUNDS - abs(v[0]))
                violations.append(self.SAFE_BOUNDS - abs(v[1]))
            return np.min(violations)

        cons = ({'type': 'ineq', 'fun': constraint_bounds})
        bnds = ((-5, 5), (-5, 5), (-np.pi, np.pi), (0.8, 1.2))
        sol = minimize(objective, self.opt_state, method='SLSQP', bounds=bnds, constraints=cons)
        return sol.x if sol.success else self.opt_state

    # --- CONTROL LOOP ---
    def control_loop(self):
        if not all(self.robot_active): return

        # Check if we are in "Holding Pattern" (Success state)
        if self.formation_achieved:
            if time.time() - self.hold_start_time > self.WAIT_TIME:
                self.mission_idx += 1
                if self.mission_idx >= len(self.MISSION):
                    self.get_logger().info("ALL MISSIONS COMPLETE.")
                    self.stop_all()
                    return
                else:
                    self.load_mission(self.mission_idx)
                    self.get_logger().info(f"MORPHING TO: {self.MISSION[self.mission_idx]['name']}")
            else:
                self.stop_all()
                return

        # 1. Calculate Targets
        tx, ty, theta, s = self.solve_optimal_formation()
        self.opt_state = np.array([tx, ty, theta, s])
        
        R = np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
        target_vertices = (s * self.F0 @ R.T) + np.array([tx, ty])

        # 2. Assignment (Hungarian Algorithm)
        cost_matrix = np.zeros((3, 3))
        for r in range(3):
            for v in range(3):
                cost_matrix[r, v] = np.linalg.norm(self.positions[r] - target_vertices[v])
        row_ind, col_ind = linear_sum_assignment(cost_matrix)

        # 3. Execution & Data Collection
        max_error = 0.0
        robot_stats = {} # Store info for Final Report
        
        for i in range(3):
            robot_idx = row_ind[i]
            vertex_idx = col_ind[i]
            target = target_vertices[vertex_idx]
            current = self.positions[robot_idx]
            
            dx = target[0] - current[0]
            dy = target[1] - current[1]
            dist = math.sqrt(dx**2 + dy**2)
            
            # STORE DATA (But don't print yet!)
            real_id = robot_idx + 1
            robot_stats[real_id] = {
                'target': target,
                'current': current,
                'error_x': dx,
                'error_y': dy
            }
            
            max_error = max(max_error, dist)

            # Avoidance Logic
            obs_vec = self.obs_vectors[real_id]
            obs_dist = math.sqrt(obs_vec[0]**2 + obs_vec[1]**2)
            rep_x, rep_y = 0.0, 0.0
            
            if obs_dist > 0.01: 
                yaw = self.yaws[robot_idx]
                gx = obs_vec[0] * math.cos(yaw) - obs_vec[1] * math.sin(yaw)
                gy = obs_vec[0] * math.sin(yaw) + obs_vec[1] * math.cos(yaw)
                scale = self.OBS_GAIN * (1.0 / (obs_dist**2))
                rep_x = -gx * scale
                rep_y = -gy * scale

            final_x = dx + rep_x
            final_y = dy + rep_y
            
            msg = Twist()
            
            # Simple Proportional Controller
            if dist > self.SUCCESS_TOLERANCE: 
                desired_yaw = math.atan2(final_y, final_x)
                yaw_err = desired_yaw - self.yaws[robot_idx]
                while yaw_err > math.pi: yaw_err -= 2*math.pi
                while yaw_err < -math.pi: yaw_err += 2*math.pi
                
                msg.angular.z = 1.5 * yaw_err
                if abs(yaw_err) < 0.5:
                    speed = min(0.25, 0.5 * dist)
                    if obs_dist > 0.01: speed *= 0.5 
                    msg.linear.x = max(0.05, speed) 
            else:
                # Align heading to 0 (optional)
                target_heading = 0.0 
                yaw_err = target_heading - self.yaws[robot_idx]
                while yaw_err > math.pi: yaw_err -= 2*math.pi
                while yaw_err < -math.pi: yaw_err += 2*math.pi
                if abs(yaw_err) > 0.05: msg.angular.z = 0.8 * yaw_err
                msg.linear.x = 0.0
            
            self.vel_pubs[real_id].publish(msg)

        # 4. FINAL REPORT GENERATION (Only happens ONCE at the end)
        elapsed = time.time() - self.mission_start_time

        if max_error < self.SUCCESS_TOLERANCE or elapsed > self.TIMEOUT_LIMIT:
            reason = "SUCCESS" if max_error < self.SUCCESS_TOLERANCE else "TIMEOUT"
            
            # --- PRINT THE TABLE HERE ---
            self.get_logger().info(f"\n{'='*60}\nFINAL REPORT: {self.MISSION[self.mission_idx]['name']} ({reason})\n{'='*60}")
            for rid in [1, 2, 3]:
                s = robot_stats[rid]
                log_msg = (
                    f"ID {rid} | "
                    f"Target: ({s['target'][0]:.2f}, {s['target'][1]:.2f}) | "
                    f"Actual: ({s['current'][0]:.2f}, {s['current'][1]:.2f}) | "
                    f"Error: ({s['error_x']:.2f}, {s['error_y']:.2f})"
                )
                self.get_logger().info(log_msg)
            self.get_logger().info("="*60)
            # ----------------------------

            self.formation_achieved = True
            self.hold_start_time = time.time()
            self.stop_all()

    def stop_all(self):
        for i in range(1, 4): self.vel_pubs[i].publish(Twist())

def main():
    rclpy.init()
    node = SwarmFinalReport()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.stop_all(); rclpy.shutdown()

if __name__ == '__main__':
    main()
