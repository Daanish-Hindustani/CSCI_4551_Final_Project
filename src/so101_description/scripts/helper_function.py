"""
Helper functions for the pick_block.py file
"""

import json
import math
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from so101_perception.detection import transform
from so101_perception.wrist_camera import project_targets
from trajectory_msgs.msg import JointTrajectoryPoint

from placo_ik import PlacoClient

ARM = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
# We reset to a standard position to allow overhead cam to view blocks + bins
PARK = [1.5, -0.5, 0.5, 1.0, 0.0]


def park(state):
    """Move the arm out of the overhead camera view and wait for it to settle."""
    run_action(state, state.arm, ARM, PARK, 4)
    wait_until_at(state, PARK)


def wait_until_at(state, goal_joints):
    """Wait up to three seconds for every arm joint to reach its target.

    Use measured joint angles and require each error to be at most 0.05 rad.
    """
    goal_joints = np.array(goal_joints)
    # Set a deadline so no infinte loop
    deadline = time.monotonic() + 3.0
    while True:
        current_joints = np.array([state.joints[joint] for joint in ARM])
        error = np.max(np.abs(current_joints - goal_joints))
        if error <= 0.05:
            return
        if not rclpy.ok() or time.monotonic() >= deadline:
            raise RuntimeError('Error')
        rclpy.spin_once(state.node, timeout_sec=0.1)


def on_joints(state, msg):
    """
    store the latest measured joint positions.
    """
    joints = {}
    for name, position in zip(msg.name, msg.position):
        joints[name] = position
    state.joints = joints


def on_wrist_blobs(state, msg):
    """
    Decode wrist camera blobs to track detections.
    """
    state.wrist_blobs = json.loads(msg.data)
    state.wrist_count += 1


def on_overhead_objects(state, msg):
    """
    Decode overhead block to track bin.
    """
    state.overhead_objects = json.loads(msg.data)
    state.overhead_count += 1


def on_camera_info(state, msg):
    """
    store wrist camera calibration.
    """
    state.camera_info = msg


def wait_for_overhead(state):
    """
    waits for three new overhead detections to arrive.
    """
    target_count = state.overhead_count + 3
    deadline = time.monotonic() + 5.0
    while state.overhead_count < target_count:
        if not rclpy.ok() or time.monotonic() >= deadline:
            raise RuntimeError('Error')
        rclpy.spin_once(state.node, timeout_sec=0.1)


def run_action(state, client, names, positions, seconds):
    """
    Sends actions to the arm.
    """
    # builds a trajectory with one joint target and a time to reach it.
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = names
    point = JointTrajectoryPoint()
    point.positions = [float(value) for value in positions]
    point.time_from_start.sec = seconds
    goal.trajectory.points.append(point)
    # Sends goal to ros
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(state.node, future)
    handle = future.result()
    if handle is None or not handle.accepted:
        raise RuntimeError('Controller rejected trajectory')
    # sait for execution and waits for completion
    result = handle.get_result_async()
    rclpy.spin_until_future_complete(state.node, result)
    if result.result().result.error_code != 0:
        raise RuntimeError(f'Trajectory failed')


def plan_motion(state, target, stage="arm move"):
    """
    return arm joint angles for a desired tool pose using IK.
    """
    seed = state.solver.make_configuration({j: state.joints[j] for j in ARM})
    q = state.solver.solve_goal(seed, target, n_iters=700)
    error = np.linalg.norm(state.solver.fk(q)[:3, 3] - target[:3, 3])
    if not np.isfinite(q).all() or not np.isfinite(error) or error > 0.01:
        raise RuntimeError(f'{stage}: IK position error {error:.4f} m, limit 0.0100 m')
    return [q[state.solver.joint_names.index(joint)] for joint in ARM]


def move(state, target, seconds=4, stage="arm move"):
    """
    plans a tool move, send its joint target, and wait for the arm to settle
    """
    positions = plan_motion(state, target, stage)
    run_action(state, state.arm, ARM, positions, seconds)
    wait_until_at(state, positions)


def pose(x, y, z):
    """
    builds a 4x4 tool pose
    """
    yaw = math.atan2(y, x) + math.pi
    c, s = math.cos(yaw), math.sin(yaw)
    target = np.eye(4)
    target[:3, :3] = [[c, s, 0], [s, -c, 0], [0, 0, -1]]
    target[:3, 3] = [x, y, z]
    return target


def frame_to_camera(robot):
    """
    Takes in the URDF and return the wrist frame pose relative to the tool
    """
    joint_transforms = []
    for name in ('gripper_frame_joint', 'wrist_camera_joint', 'wrist_camera_optical_joint'):
        origin = robot.find(f"./joint[@name='{name}']/origin")
        xyz = [float(value) for value in origin.attrib['xyz'].split()]
        rpy = [float(value) for value in origin.attrib['rpy'].split()]
        joint_transforms.append(transform(xyz, rpy))

    gripper_to_tool, gripper_to_camera, camera_to_optical = joint_transforms
    tool_to_gripper = np.linalg.inv(gripper_to_tool)
    return tool_to_gripper @ gripper_to_camera @ camera_to_optical


def observation_pose(state, target, block):
    """
    finds where to put the arm so the wrist camera can see the block
    """
    # waiting for wrist camera calibration.
    deadline = time.monotonic() + 5.0
    while state.camera_info is None:
        if not rclpy.ok() or time.monotonic() >= deadline:
            raise RuntimeError('Error with IK')
        rclpy.spin_once(state.node, timeout_sec=0.1)

    info = state.camera_info
    k = np.array(info.k).reshape(3, 3)
    seed = state.solver.make_configuration({j: state.joints[j] for j in ARM})
    yaw = math.atan2(block[1], block[0])
    radial = np.array([math.cos(yaw), math.sin(yaw)])
    best_margin = 39.0
    best_joints = None
    # trying different adjustments around the approach pose.
    for height in (0.0, 0.02, -0.02, 0.04):
        for offset in (0.0, 0.025, -0.025, 0.05):
            for tilt in (0.0, 0.3, -0.3):
                pose = target.copy()
                pose[:2, 3] += offset * radial
                pose[2, 3] += height
                pose[:3, :3] = target[:3,:3] @ transform([0, 0, 0], [0, tilt, 0])[:3, :3]
                # solve IK and then verifying FK.
                q = state.solver.solve_goal(seed.copy(), pose, n_iters=700)
                tool = state.solver.fk(q)
                error = np.linalg.norm(tool[:3, 3] - pose[:3, 3])
                if not np.isfinite(q).all() or not error <= 0.01:
                    continue
                
                camera = tool @ state.tool_to_camera
                expected = camera[:3, :3].T @ (block - camera[:3, 3])
                if expected[2] <= 0:
                    continue
                
                pixel = (k @ expected)[:2] / expected[2]
                margin = min(pixel[0], info.width - pixel[0],
                             pixel[1], info.height - pixel[1])
                if margin >= 40 and margin > best_margin:
                    best_margin = margin
                    best_joints = q.copy()
    if best_joints is None:
        raise RuntimeError(
            'No reachable pose')
    return [best_joints[state.solver.joint_names.index(joint)] for joint in ARM]


def locate_block(state, color, block, width, approach):
    """
    Use the overhead estimate to choose a wrist camera view, then project
    fresh wrist detections onto the block's top surface.
    """
    joints = observation_pose(state, approach, block)
    k = np.array(state.camera_info.k).reshape(3, 3)
    if k[0, 0] <= 0 or k[1, 1] <= 0:
        raise RuntimeError('Error')

    # move to the wrist viewing pose.
    run_action(state, state.arm, ARM, joints, 4)
    wait_until_at(state, joints)
    # wait for wrist detections.
    target_count = state.wrist_count + 3
    deadline = time.monotonic() + 5.0
    while state.wrist_count < target_count:
        if not rclpy.ok() or time.monotonic() >= deadline:
            raise RuntimeError('no detections from the wrist camera')
        rclpy.spin_once(state.node, timeout_sec=0.1)
    # calc the wrist camera pose from the measured arm angle
    q = state.solver.make_configuration({j: state.joints[j] for j in ARM})
    camera = state.solver.fk(q) @ state.tool_to_camera
    points = project_targets(state.wrist_blobs.get(color, []), k, camera,
                             block[2], block[:2], block_size=width)
    if points is not None and len(points):
        xy = min(points, key=lambda point: math.dist(point, block[:2]))
        if math.dist(xy, block[:2]) <= 0.05:
            return xy
    raise RuntimeError(' could not locate the block')


def setup(state):
    """
    Wait for both controllers and measured joint angles, then initialize IK.
    Read the camera transform and prepare a temporary URDF with the jaw fixed
    for arm IK and the mesh paths resolved.
    """
    for client in (state.arm, state.gripper):
        if not client.wait_for_server(timeout_sec=30):
            raise RuntimeError(
                'Trajectory controller unavailable; start the simulation first')
    deadline = time.monotonic() + 30.0
    while state.joints is None or any(joint not in state.joints for joint in ARM):
        if not rclpy.ok() or time.monotonic() >= deadline:
            raise RuntimeError('Joint states unavailable')
        rclpy.spin_once(state.node, timeout_sec=0.1)

    share = Path(get_package_share_directory('so101_description'))
    robot = ET.parse(share / 'urdf/so101.urdf')
    state.tool_to_camera = frame_to_camera(robot)
    robot.find(".//joint[@name='gripper']").set('type', 'fixed')
    for mesh in robot.iter('mesh'):
        mesh.set('filename', str(
            share / mesh.get('filename').removeprefix('package://so101_description/')))

    state.tmp = tempfile.TemporaryDirectory()
    path = Path(state.tmp.name) / 'robot.urdf'
    robot.write(path)
    # placo runs in the project's .venv; see placo_ik.py for why.
    state.solver = PlacoClient(path, 'gripper_frame_link', rot_weight=0.02)
