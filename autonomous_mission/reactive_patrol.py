import time
import math
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


class LidarGuard(Node):
    """Monitors front-arc LiDAR ranges (+/- 20 deg) for unexpected close obstacles."""

    def __init__(self, stop_distance: float = 0.45):  # 1. Start driving to the waypoint
        super().__init__('lidar_guard')		  # What this does:initializes the node,definitions

        self.declare_parameter('stop_distance', 0.45)
        self.stop_distance = self.get_parameter('stop_distance').value
        self.min_front_dist = float('inf')
        self.hazard_detected = False
        self.subscription = self.create_subscription(
            LaserScan,
                '/scan',
            self.scan_callback,
            10
        )

    def scan_callback(self, msg: LaserScan):				# What this does: sends and receives messages like a mailbox
        total = len(msg.ranges)
        if total == 0:
            return

        # Front arc: indices 0..20 (0 to +20 deg) and last 20 indices (-20 to 0 deg) 
        front_arc = list(msg.ranges[:20]) + list(msg.ranges[-20:]) #what this block does: gets the front arc of the lidar scan, which is 40 degrees in total
        valid_ranges = [
            r for r in front_arc
            if math.isfinite(r) and max(msg.range_min, 0.12) < r < msg.range_max
        ]

        if valid_ranges:
            self.min_front_dist = min(valid_ranges)
            self.hazard_detected = self.min_front_dist < self.stop_distance
        else:
            self.min_front_dist = float('inf')
            self.hazard_detected = False


def create_pose(navigator: BasicNavigator, x: float, y: float, yaw_deg: float) -> PoseStamped:	# 2. Keep checking LiDAR while driving
    pose = PoseStamped()									#What this does: Sets poses, dof in map
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0

    yaw_rad = math.radians(yaw_deg)
    pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
    pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
    return pose


def main():											
    rclpy.init()								# 1. Start driving to the waypoint
    navigator = BasicNavigator()						# What this does: activates driving
    navigator.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

    guard = LidarGuard(stop_distance=0.45)
    guard.declare_parameter('wait_seconds', 3.0)
    guard.declare_parameter('max_attempts', 2)
    guard.declare_parameter('waypoint_names', ['Waypoint 1', 'Waypoint 2'])
    guard.declare_parameter('waypoints', [1.0, 0.5, 0.0, 0.25, 0.9, 90.0])

    wait_seconds = guard.get_parameter('wait_seconds').value
    max_attempts = guard.get_parameter('max_attempts').value
    names = guard.get_parameter('waypoint_names').value
    flat_wps = guard.get_parameter('waypoints').value
    navigator.get_logger().info('Waiting for Nav2 to become active...')
    navigator.waitUntilNav2Active()
    navigator.get_logger().info('Nav2 active! Starting reactive LiDAR-guarded patrol.')

    
    mission_waypoints = [
        ('Waypoint 1', 1.0, 0.5, 0.0),
        ('Waypoint 2', 0.25, 0.9, 90.0),
    ]
    mission_waypoints = [
    (names[i // 3] if i // 3 < len(names) else f'Waypoint {i // 3 + 1}',
     flat_wps[i], flat_wps[i + 1], flat_wps[i + 2])
    for i in range(0, len(flat_wps), 3)
]

    for name, x, y, yaw in mission_waypoints:
        attempts = 0
        max_attempts = 2

        while attempts < max_attempts:								# 2. Keep checking LiDAR while driving
            attempts += 1
            goal_pose = create_pose(navigator, x, y, yaw)
            navigator.get_logger().info(f'Navigating to {name} ({x}, {y}) [Attempt {attempts}/{max_attempts}]...')
            navigator.goToPose(goal_pose)

            last_log = time.time()
            preempted_by_hazard = False

            while not navigator.isTaskComplete():
                rclpy.spin_once(guard, timeout_sec=0.05)
                rclpy.spin_once(navigator, timeout_sec=0.05)
                
            if guard.hazard_detected:							# 3. If something gets too close, stop and set a flag
                    guard.get_logger().warn(
                        f'HAZARD ALERT: Obstacle at {guard.min_front_dist:.2f} m! Canceling goal...'
                    )
                    navigator.cancelTask()
                    preempted_by_hazard = True
                    break

            if time.time() - last_log >= 2.0:                    
                    feedback = navigator.getFeedback()
                    dist = feedback.distance_remaining if feedback else 0.0
                    navigator.get_logger().info(
                        f'  -> {name}: {dist:.2f} m left | Front clearance: {guard.min_front_dist:.2f} m'
                    )
                    last_log = time.time()

            if preempted_by_hazard:				# 4. After the loop, check if we stopped because of a hazard or because we arrived
                guard.get_logger().info('Waiting 3s for obstacle to clear...')
                wait_end = time.time() + 3.0
                while time.time() < wait_end:
                    rclpy.spin_once(guard, timeout_sec=0.1)
                if attempts >= max_attempts:
                    guard.get_logger().error(f'{name} remains blocked after retry. Skipping waypoint!')
                continue

            result = navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                navigator.get_logger().info(f'Reached {name}! Pausing 2s for survey scan...')
                time.sleep(2.0)
                break
            else:
                navigator.get_logger().error(f'Navigation to {name} ended with {result}. Skipping.')
                break

    navigator.get_logger().info('Reactive patrol mission complete.')
    guard.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
