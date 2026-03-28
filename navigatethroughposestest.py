#! /usr/bin/env python3

import argparse
import math
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.duration import Duration
from tf_transformations import euler_from_quaternion, quaternion_from_euler



TRIANGLE_LENGTH = 1.5        # meters
SPREAD_DEG = 60.0          # degrees dont change this one
GOAL_TIMEOUT = 120.0       # seconds can change
LOCAL_TIMEOUT = 120.0       # seconds can change
#so 24 minutes for navigation to end, we can make this significantly faster by implementing aruco detection but no time



def parse_goal_string(goal_str):
    x, y, yaw = goal_str.split(',')
    return float(x), float(y), float(yaw)


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--goal',
        action='append',
        required=True,
        type=parse_goal_string,
        help='Goal as x,y,yaw_deg (repeatable)'
    )
    return parser.parse_args()



def make_pose(navigator, x, y, yaw_deg):
    qx, qy, qz, qw = quaternion_from_euler(0, 0, math.radians(yaw_deg))

    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw

    return pose


# poses for local search
def triangleangles(goal_pose):
    cx = goal_pose.pose.position.x
    cy = goal_pose.pose.position.y

    q = goal_pose.pose.orientation
    roll, pitch, center_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])

    half_spread = math.radians(SPREAD_DEG / 2.0)
    poses = []

    for offset in [half_spread, -half_spread]:
        angle = center_yaw + offset

        px = cx + TRIANGLE_LENGTH * math.cos(angle)
        py = cy + TRIANGLE_LENGTH * math.sin(angle)

        inward_yaw = math.atan2(cy - py, cx - px)
        qx, qy, qz, qw = quaternion_from_euler(0, 0, inward_yaw)

        pose = PoseStamped()
        pose.header.frame_id = goal_pose.header.frame_id
        pose.header.stamp = goal_pose.header.stamp
        pose.pose.position.x = px
        pose.pose.position.y = py
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        poses.append(pose)

    return poses[0], poses[1]



def wait_for_task(navigator, task, timeout):
    start = navigator.get_clock().now()

    while not navigator.isTaskComplete(task=task):
        if navigator.get_clock().now() - start > Duration(seconds=timeout):
            navigator.cancelTask()
            break

    return navigator.getResult()


def local_search(navigator, triangleposes):
    for pose in triangleposes:
        task = navigator.goToPose(pose)
        result = wait_for_task(navigator, task, LOCAL_TIMEOUT)

        if result != TaskResult.SUCCEEDED:
            return False

    return True


def run_goal(navigator, x, y, yaw):
    goal_pose = make_pose(navigator, x, y, yaw)

    task = navigator.goToPose(goal_pose)
    result = wait_for_task(navigator, task, GOAL_TIMEOUT)

    if result == TaskResult.SUCCEEDED:
        pose1, pose2 = triangleangles(goal_pose)
        return local_search(navigator, [pose1, pose2])

    return False



def main():
    args = parse_args()
    rclpy.init()

    navigator = BasicNavigator()

    initial_pose = make_pose(navigator, 0, 0, 0)
    navigator.setInitialPose(initial_pose)
    navigator.waitUntilNav2Active()

    for i, (x, y, yaw) in enumerate(args.goal):
        print(f"\nGoal {i+1}: ({x}, {y}, {yaw})")

        success = run_goal(navigator, x, y, yaw)

        if not success:
            print("Stopping early.")
            break

    navigator.lifecycleShutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()