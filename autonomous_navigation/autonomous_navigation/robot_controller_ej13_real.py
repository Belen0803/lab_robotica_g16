import math

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

import tf2_ros
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped transform support on Buffer)

from geometry_msgs.msg import TwistStamped
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path
from rclpy.qos import qos_profile_sensor_data


class TurtlebotController(Node):

    def __init__(self):
        super().__init__('robot_controller')

        # Tolerancia de llegada (< 0.13 m para superar la evaluación)
        self.goal_tol = 0.13

        # Parámetros del controlador punto a punto y seguimiento de path
        self.declare_parameter('max_linear_vel', 0.18)
        self.declare_parameter('max_angular_vel', 1.0)
        self.declare_parameter('k_linear', 1.2)
        self.declare_parameter('k_angular', 2.2)
        self.declare_parameter('lookahead_distance', 0.35)

        # Parámetros de seguridad para evasión
        self.declare_parameter('obstacle_distance', 0.48)
        self.declare_parameter('clear_distance', 0.68)
        self.declare_parameter('avoid_turn_vel', 0.9)

        # Estado del objetivo y trayectoria (Path)
        self.goal = PoseStamped()
        self.goal_received = False
        self.path_poses = []
        self.path_index = 0
        self.last_path_coords = []
        
        # Datos del sensor láser
        self.front_distance = None
        self.left_clearance = 0.0
        self.right_clearance = 0.0
        self.left_skirt_distance = 0.0
        self.right_skirt_distance = 0.0
        self.safety_min_distance = None
        self.last_scan_time = None
        self.scan_msg = None

        # Estado de evasión y alineación
        self.avoiding = False
        self.avoid_direction = 1.0
        self.avoid_start_distance = None
        self.avoid_start_time = None
        self.align_direction = None

        # TF2 buffer/listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Publicadores y suscriptores
        self.cmd_vel_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(PoseStamped, 'goal_pose', self.goal_callback, 10)
        self.create_subscription(Path, 'path', self.path_callback, 10)
        self.create_subscription(
            LaserScan,
            'scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info('Robot controller started')
        self.timer = self.create_timer(0.1, self.command)

    def stop_robot(self):
        self.get_logger().info('Stop robot')
        self.publish(0.0, 0.0)

    def goal_callback(self, goal):
        self.get_logger().info(
            f'Goal received! x: {goal.pose.position.x:.2f}, y: {goal.pose.position.y:.2f}'
        )
        self.path_poses = []
        self.path_index = 0
        self.goal = goal
        if not self.goal.header.frame_id:
            self.goal.header.frame_id = 'odom'
        self.goal_received = True
        self.avoiding = False
        self.avoid_start_time = None
        self.align_direction = None

    def path_callback(self, msg):
        if not msg.poses:
            self.get_logger().warn('Received empty path')
            return

        new_coords = [
            (round(p.pose.position.x, 3), round(p.pose.position.y, 3))
            for p in msg.poses
        ]
        if new_coords == self.last_path_coords:
            return

        self.last_path_coords = new_coords
        default_frame = msg.header.frame_id if msg.header.frame_id else 'odom'
        poses = []
        for pose_stamped in msg.poses:
            wp = PoseStamped()
            wp.header.frame_id = pose_stamped.header.frame_id if pose_stamped.header.frame_id else default_frame
            wp.pose = pose_stamped.pose
            poses.append(wp)

        self.path_poses = poses
        self.path_index = 0
        self.goal = self.path_poses[0]
        self.goal_received = True
        self.avoiding = False
        self.avoid_start_time = None
        self.align_direction = None
        self.get_logger().info(f'Path received with {len(self.path_poses)} waypoints')

    def update_active_waypoint(self):
        if not self.path_poses:
            return

        lookahead = self.get_parameter('lookahead_distance').value

        while self.path_index < len(self.path_poses) - 1:
            curr_wp = self.path_poses[self.path_index]
            curr_wp.header.stamp = rclpy.time.Time().to_msg()
            try:
                local_curr = self.tf_buffer.transform(curr_wp, 'base_footprint')
            except (tf2_ros.LookupException,
                    tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException):
                break

            curr_dist = math.hypot(local_curr.pose.position.x, local_curr.pose.position.y)

            # Si estamos dentro del radio lookahead de un punto intermedio, pasamos al siguiente
            if curr_dist < lookahead:
                self.path_index += 1
                continue

            # Si estamos rodeando un obstáculo y el siguiente waypoint ya queda más cerca que el actual, avanzamos
            if self.avoiding:
                next_wp = self.path_poses[self.path_index + 1]
                next_wp.header.stamp = rclpy.time.Time().to_msg()
                try:
                    local_next = self.tf_buffer.transform(next_wp, 'base_footprint')
                    next_dist = math.hypot(local_next.pose.position.x, local_next.pose.position.y)
                    if next_dist < curr_dist and curr_dist < 0.85:
                        self.path_index += 1
                        continue
                except (tf2_ros.LookupException,
                        tf2_ros.ConnectivityException,
                        tf2_ros.ExtrapolationException):
                    pass

            break

        self.goal = self.path_poses[self.path_index]

    def scan_callback(self, msg):
        self.scan_msg = msg
        front = []
        left = []
        right = []
        left_skirt = []
        right_skirt = []
        safety_zone = []

        for i, distance in enumerate(msg.ranges):
            if math.isnan(distance) or distance <= 0.0:
                continue

            if math.isinf(distance):
                distance = msg.range_max
            elif distance < msg.range_min:
                continue

            distance = min(distance, msg.range_max)

            angle = msg.angle_min + i * msg.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))
            degrees = math.degrees(angle)

            # (+/- 20°) para no disparar evasiones con columnas laterales
            if abs(degrees) <= 20.0:
                front.append(distance)
            elif 20.0 < degrees <= 105.0:
                left.append(distance)
            elif -105.0 <= degrees < -20.0:
                right.append(distance)

            # (15° a 105°) para bordear
            if 15.0 <= degrees <= 105.0:
                left_skirt.append(distance)
            elif -105.0 <= degrees <= -15.0:
                right_skirt.append(distance)

            # (+/- 55°) para evitar roces en esquinas
            if abs(degrees) <= 55.0:
                safety_zone.append(distance)

        self.front_distance = min(front) if front else None
        self.left_clearance = min(left) if left else 0.0
        self.right_clearance = min(right) if right else 0.0
        self.left_skirt_distance = min(left_skirt) if left_skirt else 0.0
        self.right_skirt_distance = min(right_skirt) if right_skirt else 0.0
        self.safety_min_distance = min(safety_zone) if safety_zone else None
        self.last_scan_time = self.get_clock().now()

    def goal_direction_clear(self, angle, distance, max_horizon=None):
        if self.scan_msg is None:
            return False

        msg = self.scan_msg
        horizon_limit = (msg.range_max - 0.05) if max_horizon is None else max_horizon
        required = min(max(0.14, distance - 0.04), horizon_limit)
        corridor_half_width = 0.13 if distance < 0.35 else 0.16
        rays_checked = 0

        for i, reading in enumerate(msg.ranges):
            if math.isnan(reading) or reading < msg.range_min:
                continue

            if math.isinf(reading):
                if reading < 0:
                    continue
                reading = msg.range_max
            else:
                reading = min(reading, msg.range_max)

            ray_angle = msg.angle_min + i * msg.angle_increment
            error = math.atan2(
                math.sin(ray_angle - angle),
                math.cos(ray_angle - angle)
            )
            if abs(error) <= math.radians(22.0):
                rays_checked += 1

            forward_dist = reading * math.cos(error)
            lateral_dist = abs(reading * math.sin(error))

            if 0.0 < forward_dist < required and lateral_dist < corridor_half_width:
                return False

        return rays_checked >= 3

    def command(self):
        if not self.goal_received:
            self.get_logger().info('Goal not received. Waiting...')
            return

        # Actualizar waypoint activo si estamos siguiendo un Path
        self.update_active_waypoint()

        # Comprobar si se ha alcanzado el objetivo final
        if self.goal_reached():
            self.get_logger().info('GOAL REACHED!!! Stopping!')
            self.publish(0.0, 0.0)
            self.goal_received = False
            self.path_poses = []
            self.path_index = 0
            self.avoiding = False
            self.align_direction = None
            return

        # Transformar objetivo al sistema local del robot
        self.goal.header.stamp = rclpy.time.Time().to_msg()
        try:
            local_goal = self.tf_buffer.transform(self.goal, 'base_footprint')
        except (tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as ex:
            self.get_logger().warn(f'Problem TF: {ex}')
            self.publish(0.0, 0.0)
            return

        x = local_goal.pose.position.x
        y = local_goal.pose.position.y
        distance = math.hypot(x, y)
        angle = math.atan2(y, x)

        max_v = self.get_parameter('max_linear_vel').value
        max_w = self.get_parameter('max_angular_vel').value
        k_v = self.get_parameter('k_linear').value
        k_w = self.get_parameter('k_angular').value

        obstacle_d = self.get_parameter('obstacle_distance').value
        clear_d = self.get_parameter('clear_distance').value
        avoid_turn = self.get_parameter('avoid_turn_vel').value

        valid_scan = False
        if self.last_scan_time is not None and self.front_distance is not None:
            scan_age = (self.get_clock().now() - self.last_scan_time).nanoseconds / 1e9
            valid_scan = scan_age <= 1.0

        if not valid_scan:
            self.publish(0.0, 0.0)
            return

        is_final_goal = (not self.path_poses) or (self.path_index == len(self.path_poses) - 1)
        clear_goal = self.goal_direction_clear(angle, distance, 0.90 if self.avoiding else None)

        spinning_to_clear_goal = (not self.avoiding) and abs(angle) > 0.30 and clear_goal
        near_clear_goal = (not self.avoiding) and clear_goal and distance < 0.45 and is_final_goal
        effective_obstacle_d = min(obstacle_d, max(0.20, distance - 0.05))
        corner_threshold = 0.145 if near_clear_goal else (0.17 if spinning_to_clear_goal else (0.21 if self.avoiding else 0.19))
        too_close_corner = (
            self.safety_min_distance is not None
            and self.safety_min_distance < corner_threshold
            and distance > 0.22
        )

        if not self.avoiding and ((self.front_distance < effective_obstacle_d and not clear_goal) or too_close_corner):
            self.avoiding = True
            self.align_direction = None
            self.avoid_start_distance = distance
            self.avoid_start_time = self.get_clock().now()

            self.avoid_direction = 1.0 if self.left_clearance >= self.right_clearance else -1.0
            self.get_logger().info('Starting wall following')

        if self.avoiding:
            avoid_elapsed = 0.0
            if self.avoid_start_time is not None:
                avoid_elapsed = (self.get_clock().now() - self.avoid_start_time).nanoseconds / 1e9

            if avoid_elapsed >= 0.25 and not too_close_corner and clear_goal:
                self.avoiding = False
                self.get_logger().info('Returning to goal')
            else:
                if self.front_distance < 0.35 or too_close_corner:
                    turn_side_dist = (
                        self.left_clearance if self.avoid_direction > 0 else self.right_clearance
                    )
                    opp_side_dist = (
                        self.right_clearance if self.avoid_direction > 0 else self.left_clearance
                    )
                    if 0.0 < turn_side_dist < 0.24 and opp_side_dist > turn_side_dist + 0.08:
                        self.avoid_direction = -self.avoid_direction

                    angular = self.avoid_direction * min(avoid_turn, max_w)
                    self.publish(0.0, angular)
                    return

                obstacle_side = (
                    self.right_skirt_distance if self.avoid_direction > 0 else self.left_skirt_distance
                )
                if obstacle_side <= 0.0:
                    self.publish(0.0, self.avoid_direction * 0.4)
                    return

                desired_distance = 0.36
                side_error = desired_distance - obstacle_side

                if obstacle_side > 0.55 and self.front_distance > (0.55 or clear_d):
                    angular = -self.avoid_direction * 0.22
                else:
                    gain = 1.0 if side_error > 0 else 1.5
                    angular = max(-0.55, min(0.55, self.avoid_direction * gain * side_error))

                linear = min(0.16, max_v)
                self.publish(linear, angular)
                return

        # Control proporcional punto a punto
        near_wall = self.front_distance < 0.50 or (
            self.safety_min_distance is not None and self.safety_min_distance < 0.32
        )
        turn_threshold = 0.25 if near_wall else 0.65
        if abs(angle) > turn_threshold:
            if self.align_direction is None:
                side_limit = 0.48 if abs(angle) > 1.0 else 0.30
                if angle > 0.0 and 0.0 < self.left_skirt_distance < side_limit and self.right_skirt_distance > self.left_skirt_distance + 0.08:
                    self.align_direction = -1.0
                elif angle < 0.0 and 0.0 < self.right_skirt_distance < side_limit and self.left_skirt_distance > self.right_skirt_distance + 0.08:
                    self.align_direction = 1.0
                else:
                    self.align_direction = 1.0 if angle >= 0.0 else -1.0

            angular = self.align_direction * min(max_w, max(0.35, k_w * abs(angle)))
            linear = 0.0
        else:
            self.align_direction = None
            angular = max(-max_w, min(max_w, k_w * angle))
            # En waypoints intermedios mantenemos velocidad de crucero sin frenar
            effective_dist = distance if is_final_goal else max(distance, 0.35)
            linear = min(max_v, k_v * effective_dist) * max(0.35, 1.0 - 0.7 * abs(angle))

        self.publish(linear, angular)

    def goal_reached(self):
        if self.goal_received:
            # Solo damos por finalizado el objetivo si estamos en el último punto del Path (o en modo goal_pose)
            if self.path_poses and self.path_index < len(self.path_poses) - 1:
                return False

            self.goal.header.stamp = rclpy.time.Time().to_msg()
            try:
                pose_transformed = self.tf_buffer.transform(self.goal, 'base_footprint')
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as ex:
                self.get_logger().info(f'Problem TF: {ex}')
                return False

            goal_distance = math.hypot(
                pose_transformed.pose.position.x,
                pose_transformed.pose.position.y
            )
            if goal_distance < self.goal_tol:
                return True

        return False

    def publish(self, lin_vel, ang_vel):
        move_cmd = TwistStamped()
        move_cmd.header.stamp = rclpy.time.Time().to_msg()
        move_cmd.twist.linear.x = float(lin_vel)
        move_cmd.twist.angular.z = float(ang_vel)
        self.cmd_vel_pub.publish(move_cmd)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    robot = TurtlebotController()
    robot.get_logger().info('To stop robot CTRL + C')

    try:
        rclpy.spin(robot)
    except KeyboardInterrupt:
        pass

    robot.stop_robot()
    robot.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()