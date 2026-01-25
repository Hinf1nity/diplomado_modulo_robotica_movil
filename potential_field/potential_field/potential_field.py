import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import numpy as np
import math


class PotentialField(Node):
    def __init__(self):
        super().__init__('potential_field')

        # Parameters
        self.declare_parameter('obstacle_threshold', 0.5)  # meters
        self.declare_parameter('max_linear_vel', 0.25)
        self.declare_parameter('min_linear_vel', -0.25)
        self.declare_parameter('max_angular_vel', 1.0)
        self.declare_parameter('goal', (3.0, 2.0))  # relative angle to goal
        self.declare_parameter('velocity_multiplier', 1.0)

        # Subscribers and Publishers
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.pos_sub = self.create_subscription(
            Odometry, '/odom', self.position_callback, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        self.obstacle_threshold = self.get_parameter(
            'obstacle_threshold').value
        self.max_linear_vel = self.get_parameter('max_linear_vel').value
        self.min_linear_vel = self.get_parameter('min_linear_vel').value
        self.max_angular_vel = self.get_parameter('max_angular_vel').value
        self.speed_multiplier = self.get_parameter(
            'velocity_multiplier').value
        self.position = (0.0, 0.0)
        self.robot_yaw = 0.0

    def calculate_potential(self, node, end, obstacles):
        # 1. Potencial Atractivo (Distancia al objetivo)
        # Usamos distancia Euclidiana para un gradiente suave
        d_goal = math.sqrt((end[0] - node[0])**2 + (end[1] - node[1])**2)
        d_goal = max(d_goal, 0.1)  # Evitar división por cero
        k_att = 2.825

        magnitude = k_att * d_goal
        fx_att = magnitude * (end[0] - node[0]) / d_goal
        fy_att = magnitude * (end[1] - node[1]) / d_goal

        # 2. Potencial Repulsivo (Obstáculos)
        fx_rep = 0.0
        fy_rep = 0.0
        k_rep = 0.02  # Ganancia de repulsión alta para evitar paredes

        # Optimización: Solo revisar obstáculos cercanos, no todos
        # (En una implementación real usaríamos un Quadtree o KD-Tree, aquí filtramos simple)
        for obs in obstacles:
            d_obs = math.sqrt((obs[0])**2 + (obs[1])**2)

            if d_obs <= self.obstacle_threshold + 0.5 and d_obs > 0:
                magnitude_rep = k_rep * \
                    ((1.0 / d_obs) - (1.0 / (self.obstacle_threshold + 0.5))) / (d_obs**2)
                magnitude_rep = max(magnitude_rep, 0)
                fx_rep += magnitude_rep * (-obs[0] / d_obs)
                fy_rep += magnitude_rep * (-obs[1] / d_obs)
        return (fx_att + fx_rep, fy_att + fy_rep)

    def convert_scan_into_cartessian(self, scan_msg):
        angle_min = scan_msg.angle_min
        angle_increment = scan_msg.angle_increment

        obstacles = []
        for i, distance in enumerate(scan_msg.ranges):
            # Skip invalid readings
            if distance < scan_msg.range_min or \
                    distance > scan_msg.range_max or \
                    math.isinf(distance):
                continue

            angle = angle_min + i * angle_increment
            obs_x = distance * math.cos(angle)    # X component
            obs_y = distance * math.sin(angle)    # Y component

            obstacles.append((obs_x, obs_y))

        return obstacles

    def front_sector_obstacle_distance(self, scan_msg):
        # Define front sector as +/- 15 degrees
        front_angle_range = math.radians(150)
        angle_min = scan_msg.angle_min
        angle_increment = scan_msg.angle_increment
        num_ranges = len(scan_msg.ranges)

        front_distances = []

        for i in range(num_ranges):
            angle = angle_min + i * angle_increment
            if -front_angle_range <= angle <= front_angle_range:
                distance = scan_msg.ranges[i]
                if scan_msg.range_min < distance < scan_msg.range_max:
                    front_distances.append(distance)

        if front_distances:
            return min(front_distances)
        else:
            return float('inf')  # No valid readings in front sector

    def get_yaw_from_quaternion(self, q):
        # Convert quaternion to yaw angle
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def normalize_angle(self, angle):
        """Normalize angle to [-pi, pi]"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

    def position_callback(self, odom_msg):
        self.position = (odom_msg.pose.pose.position.x,
                         odom_msg.pose.pose.position.y)
        self.robot_yaw = self.get_yaw_from_quaternion(
            odom_msg.pose.pose.orientation)

    def scan_callback(self, scan_msg):
        obstacles = self.convert_scan_into_cartessian(scan_msg)
        front_obstacle_dist = self.front_sector_obstacle_distance(scan_msg)

        # Current position (robot at origin)
        node = self.position
        print(f"Robot Position: {node}")
        # Goal position based on goal angle and arbitrary distance
        goal = self.get_parameter('goal').value
        goal_end_positive = (goal[0]+0.2, goal[1]+0.2)
        goal_end_negative = (goal[0]-0.2, goal[1]-0.2)

        if node[0] <= goal_end_positive[0] and node[0] >= goal_end_negative[0] and node[1] <= goal_end_positive[1] and node[1] >= goal_end_negative[1]:
            # Already at goal
            cmd_msg = TwistStamped()
            cmd_msg.twist.linear.x = 0.0
            cmd_msg.twist.angular.z = 0.0
            self.cmd_pub.publish(cmd_msg)
            self.get_logger().info('Goal reached. Stopping robot.')
            return

        fx_total, fy_total = self.calculate_potential(node, goal, obstacles)
        force_magnitude = math.sqrt(fx_total**2 + fy_total**2)

        if force_magnitude < 0.01:  # No net force
            desired_angle = self.robot_yaw
        else:
            desired_angle = math.atan2(fy_total, fx_total)

        # Calculate steering angle error
        angle_error = desired_angle - self.robot_yaw
        angle_error = self.normalize_angle(angle_error)

        if front_obstacle_dist < self.obstacle_threshold + 0.9:
            # Obstacle too close, reduce speed
            speed_factor = (front_obstacle_dist /
                            (self.obstacle_threshold + 0.9))
            speed_factor = max(speed_factor, 0.01)  # Minimum speed factor
        else:
            speed_factor = 1.0

        linear_velocity = max(self.min_linear_vel,
                              self.max_linear_vel * speed_factor * self.speed_multiplier)
        # Set velocities
        cmd_msg = TwistStamped()
        cmd_msg.twist.linear.x = linear_velocity
        cmd_msg.twist.angular.z = np.clip(
            1 * angle_error, -self.max_angular_vel, self.max_angular_vel)
        self.get_logger().info(
            f'Linear Vel: {cmd_msg.twist.linear.x:.2f}, Angular Vel: {cmd_msg.twist.angular.z:.2f}')
        self.cmd_pub.publish(cmd_msg)


def main(args=None):
    rclpy.init(args=args)
    potential_field_node = PotentialField()
    rclpy.spin(potential_field_node)
    potential_field_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
