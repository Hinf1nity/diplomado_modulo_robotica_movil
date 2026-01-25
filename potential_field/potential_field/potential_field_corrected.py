import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import numpy as np
import math


class PotentialFieldCorrected(Node):
    def __init__(self):
        super().__init__('potential_field_corrected')

        self.declare_parameter('obstacle_threshold', 0.35)
        self.declare_parameter('max_linear_vel', 0.25)
        self.declare_parameter('min_linear_vel', 0.0)
        self.declare_parameter('max_angular_vel', 1.5)
        self.declare_parameter('goal_x', -3.0)
        self.declare_parameter('goal_y', -2.0)
        self.declare_parameter('k_att', 3.0)
        self.declare_parameter('k_rep', 0.1)

        # Subscribers and Publishers
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.pos_sub = self.create_subscription(
            Odometry, '/odom', self.position_callback, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        # Variables de estado
        self.position = (0.0, 0.0)
        self.robot_yaw = 0.0
        self.current_scan = None

        # Timer para el bucle de control
        self.create_timer(0.1, self.control_loop)

    def get_yaw_from_quaternion(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def position_callback(self, odom_msg):
        self.position = (odom_msg.pose.pose.position.x,
                         odom_msg.pose.pose.position.y)
        self.robot_yaw = self.get_yaw_from_quaternion(
            odom_msg.pose.pose.orientation)

    def scan_callback(self, scan_msg):
        self.current_scan = scan_msg

    def get_local_goal(self, global_goal):
        """
        Transforma la meta global al marco de referencia local del robot.
        Esto simplifica el cálculo: el robot siempre está en (0,0) mirando a 0 rads.
        """
        dx = global_goal[0] - self.position[0]
        dy = global_goal[1] - self.position[1]

        local_x = dx * math.cos(-self.robot_yaw) - dy * \
            math.sin(-self.robot_yaw)
        local_y = dx * math.sin(-self.robot_yaw) + dy * \
            math.cos(-self.robot_yaw)

        return (local_x, local_y)

    def calculate_forces(self, local_goal, scan_msg):
        """Calcula fuerzas en el marco local del robot"""

        d_goal = math.hypot(local_goal[0], local_goal[1])
        k_att = self.get_parameter('k_att').value

        if d_goal > 0:
            fx_att = k_att * (local_goal[0] / d_goal)
            fy_att = k_att * (local_goal[1] / d_goal)
        else:
            fx_att, fy_att = 0.0, 0.0

        fx_rep = 0.0
        fy_rep = 0.0

        k_rep = self.get_parameter('k_rep').value
        obs_thresh = self.get_parameter('obstacle_threshold').value

        angle_min = scan_msg.angle_min
        angle_inc = scan_msg.angle_increment

        # Downsampling: Procesar cada 3 o 5 rayos para eficiencia
        step = 3
        for i in range(0, len(scan_msg.ranges), step):
            d_obs = scan_msg.ranges[i]

            if d_obs < scan_msg.range_min or d_obs > scan_msg.range_max or math.isinf(d_obs):
                continue

            if d_obs < obs_thresh:
                angle = angle_min + i * angle_inc
                obs_x = d_obs * math.cos(angle)
                obs_y = d_obs * math.sin(angle)

                if obs_x < -0.15:
                    continue  # Ignorar obstáculos detrás del robot

                rep_mag = 0.5 * k_rep * ((1.0/d_obs) - (1.0/obs_thresh))**2

                if rep_mag > 4.0:
                    rep_mag = 4.0  # Limitar fuerza máxima

                fx_rep += rep_mag * (-obs_x / d_obs)
                fy_rep += rep_mag * (-obs_y / d_obs)

        return (fx_att + fx_rep, fy_att + fy_rep)

    def control_loop(self):
        if self.current_scan is None:
            return

        gx = self.get_parameter('goal_x').value
        gy = self.get_parameter('goal_y').value

        # Verificar si llegamos (Distancia Euclidiana Global)
        dist_to_goal = math.hypot(gx - self.position[0], gy - self.position[1])
        self.get_logger().info(
            f'Posicion: {self.position}, Distancia a meta: {dist_to_goal:.2f} m')

        msg = TwistStamped()

        if dist_to_goal < 0.01:
            msg.twist.linear.x = 0.0
            msg.twist.angular.z = 0.0
            self.cmd_pub.publish(msg)
            self.get_logger().info('META ALCANZADA')
            return

        local_goal = self.get_local_goal((gx, gy))

        fx, fy = self.calculate_forces(local_goal, self.current_scan)

        heading_error = math.atan2(fy, fx)

        max_v = self.get_parameter('max_linear_vel').value
        max_w = self.get_parameter('max_angular_vel').value

        angular_vel = 2.0 * heading_error
        angular_vel = np.clip(angular_vel, -max_w, max_w)

        linear_vel = max_v * math.cos(heading_error)

        front_dist = self.get_min_front_distance()
        if front_dist < 0.4:
            linear_vel *= (front_dist / 0.4)

        linear_vel = max(linear_vel, 0.0)

        msg.twist.linear.x = float(linear_vel)
        msg.twist.angular.z = float(angular_vel)
        self.cmd_pub.publish(msg)

    def get_min_front_distance(self):
        # Sector frontal +/- 15 grados
        limit = math.radians(15)
        min_d = float('inf')

        if self.current_scan:
            angle_min = self.current_scan.angle_min
            inc = self.current_scan.angle_increment

            for i, r in enumerate(self.current_scan.ranges):
                angle = angle_min + i * inc
                if -limit < angle < limit:
                    if self.current_scan.range_min < r < self.current_scan.range_max:
                        if r < min_d:
                            min_d = r
        return min_d


def main(args=None):
    rclpy.init(args=args)
    node = PotentialFieldCorrected()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
