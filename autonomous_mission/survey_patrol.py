import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped


def make_pose(navigator, x, y, w=1.0):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.w = w
    return pose


def main():
    rclpy.init()                      # 1. initialize ROS first
    navigator = BasicNavigator()      # 2. then create the node

    navigator.waitUntilNav2Active()   # waits for AMCL + bt_navigator by default

    waypoints = [
        make_pose(navigator, 1.0, 0.0),
        make_pose(navigator, 1.0, 1.0),
        # ...your waypoints
    ]

    navigator.followWaypoints(waypoints)
    while not navigator.isTaskComplete():
        pass  # or print feedback here

    print(navigator.getResult())
    #navigator.lifecycleShutdown()     # optional: shuts down Nav2 too; drop it if you want Nav2 to keep running
    rclpy.shutdown()


if __name__ == '__main__':
    main()
