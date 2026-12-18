#!/usr/bin/env python3
"""
Sort blocks into bins of the same color.
Configures the ROS node, subscribe to joint and camera data, and connect
to the arm and gripper controllers. Load the robot model for IK and FK.
Then excutes action to sort blocks.
"""

import math
from functools import partial
import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, JointState
from std_msgs.msg import String
from so101_perception.detection import transform

from helper_function import (
    ARM,
    locate_block,
    move,
    on_camera_info,
    on_joints,
    on_overhead_objects,
    on_wrist_blobs,
    park,
    plan_motion,
    pose,
    run_action,
    setup,
    wait_for_overhead,
    wait_until_at,
)


# This is an class which hold a state, basiclly just varibles I can pass around
class PickupState:
    def __init__(self, node):
        self.node = node
        self.joints = None
        self.wrist_blobs = {}
        self.wrist_count = 0
        self.camera_info = None
        self.overhead_objects = []
        self.overhead_count = 0
        self.arm = None
        self.gripper = None
        self.tool_to_camera = None
        self.tmp = None
        self.solver = None


# Initial Setup
def configure(node):
    """
    This is just the init config of the pick up logic. 
    Items such as defaults for the robots pick up movments, orentiation, etc are set
    Nodes and subscriptions are also set to get enough data to calculate the IK and FK.
    """

    # Default value for color we are sorting on
    node.declare_parameter('color', '')
    # Default value for how close the gripper gets before it starts it final desent(this prevents issue with jaw orential and accidental bumping)
    node.declare_parameter('approach_height', 0.081)
    # Default value for how far above the bin the gripper should drop the block
    node.declare_parameter('release_clearance', 0.07)
    # Default buffer for grip postion on the block(finds optimal grip placement)
    node.declare_parameter('grasp_depth', 0.0065)
    # Orentints gripper to be parrallel with block
    node.declare_parameter('grasp_yaw_offset_deg', 90.0)
    # Centers gripper with block
    node.declare_parameter('jaw_center_offset', 0.016)
    # Open gripper to max to help with positioning
    node.declare_parameter('open', 0.8)
    # Closed gripper a bit before decent
    node.declare_parameter('grasp_open', 0.35)
    # Ammount to close gripper to
    node.declare_parameter('closed', 0.0)

    # State of robot, task, enviroment(just varibles)
    state = PickupState(node)

    # Setting up subscriptions for join state of the robot
    node.create_subscription(
        JointState, '/joint_states', partial(on_joints, state), 10)
    # Setting up subscriptions for wrist camera detection
    node.create_subscription(
        String, '/vision_node/wrist_blobs', partial(on_wrist_blobs, state), 1)
    # subscriptions for wrist calibration
    node.create_subscription(
        CameraInfo, '/wrist_camera/camera_info',
        partial(on_camera_info, state), qos_profile_sensor_data)
    # Subscription for overhead camera
    node.create_subscription(
        String, '/vision_node/overhead_objects', partial(on_overhead_objects, state), 1)

    # Client to push movment of the robot
    state.arm = ActionClient(
        node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    state.gripper = ActionClient(
        node, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
    return state


def run(state):
    """
    This is the main run function of the pickup and drop task.
    """

    #1. Set up IK solver, controlers etc
    setup(state)
    color_filter = state.node.get_parameter('color').value

    #2. Park robot on the side for the overhead camera to find blocks and bins
    park(state)

    while rclpy.ok():
        # Waits for information(block/bin positions)
        wait_for_overhead(state)

        bins = {}
        targets = []

        # Sorts blocks and bins from inital overhead reading
        for color, kind, xyz, width in state.overhead_objects:
            if kind == 'bin':
                bins[color] = xyz
            elif kind == 'block' and (not color_filter or color == color_filter):
                targets.append((color, xyz, width))

        # We finished the sorting
        if not targets:
            state.node.get_logger().info('No blocks left to sort')
            return

        # Find a block to sort(not per loop we recalculate the blocks that need to be sorted)
        selected_target = None
        for target in targets:
            color, _, _ = target
            if color in bins:
                selected_target = target
                break

        # No blocks left
        if selected_target is None:
            state.node.get_logger().warn(
                f'Stopping: no bin detected for remaining block colors '
                f'{sorted({color for color, _, _ in targets})}')
            break

        # Pick the block and place it in bin
        color, block, width = selected_target
        pick_and_place(state, color, block, width, bins[color])

        # Move the arm to the side so the overhead camera can confrim block is sorted
        park(state)
        wait_for_overhead(state)

        # Verifyes the block has been picked up
        block_still_near_pickup = False
        for detected_color, kind, xyz, _ in state.overhead_objects:
            if detected_color != color or kind != 'block':
                continue
            distance = math.dist(xyz[:2], block[:2])
            if distance < width / 2:
                block_still_near_pickup = True
                break

        if block_still_near_pickup:
            state.node.get_logger().warn(
                f'Stopping: {color} block is still at its pickup position after pick and place')
            break


def pick_and_place(state, color, block, width, bin_xyz):
    """
    Pick up a block and release it over its matching bin.
    Use the block color, width, and overhead XYZ to locate it with the wrist camera.
    Use IK to plan moves and FK to check the grasp pose before closing the jaws.
    bin_xyz gives the destination bin position in the robot base frame.
    """

    # Defines Z cord so grippers 6.5 mm below the top so the jaws can close around the sides.
    grasp_z = block[2] - state.node.get_parameter('grasp_depth').value
    # Set the approach height 8.1 cm above the grasp target by default so the gripper can line up before descending
    approach_z = grasp_z + state.node.get_parameter('approach_height').value
    # Build the release pose directly over the bin, 7 cm above its top by default.
    release = pose(*bin_xyz[:2], bin_xyz[2] + state.node.get_parameter('release_clearance').value)


    # Check reachability before closing the gripper on a block.
    seed = state.solver.make_configuration({j: state.joints[j] for j in ARM})
    q = state.solver.solve_goal(seed, release, n_iters=700)
    release_error = np.linalg.norm(state.solver.fk(q)[:3, 3] - release[:3, 3])
    if not np.isfinite(q).all() or not release_error <= 0.01:
        raise RuntimeError(
            f'Bin release pose is unreachable: IK position error {release_error:.4f} m (limit 0.01 m)')

    # Opens gripper before pick up
    run_action(state, state.gripper, ['gripper'], [state.node.get_parameter('open').value], 2)

    # Uses wrist cam to identify x/y for better positioning
    xy = locate_block(state, color, block, width, pose(*block[:2], approach_z))

    # Sets the target position
    approach = pose(*block[:2], approach_z)
    #Replaces X and Y with the wrist camera’s refined estimate.
    approach[:2, 3] = xy
    yaw = math.radians(state.node.get_parameter('grasp_yaw_offset_deg').value)
    # Rotates the gripper around its local Z axis
    approach[:3, :3] = approach[:3, :3] @ transform([0, 0, 0], [0, 0, yaw])[:3, :3]
    # Shifts the tool target sideways
    approach[:2, 3] += state.node.get_parameter('jaw_center_offset').value * approach[:2, 0]

    # Tries multiple offsets incase IK cant solve
    ik_errors = []
    for offset in (0.0, -0.01, 0.01, -0.02):
        approach[2, 3] = approach_z + offset
        try:
            # IK solver
            positions = plan_motion(state, approach, stage='grasp approach')
            break
        except RuntimeError as exc:
            ik_errors.append(f'offset {offset:+.2f}: {exc}')
    else:
        raise RuntimeError('No reachable grasp; ' + '; '.join(ik_errors))
    
    # send the planned joint angles to the arm controller.
    run_action(state, state.arm, ARM, positions, 4)

    # wait until the measured arm angles are within region.
    wait_until_at(state, positions)

    # set the jaws to the opening used for descent.
    run_action(state, state.gripper, ['gripper'], [state.node.get_parameter('grasp_open').value], 2)

    grasp = approach.copy()
    # set the target Z coord to the grasp height.
    grasp[2, 3] = grasp_z
    # IK will plan and execute the descent.
    move(state, grasp, stage='grasp descent')
    # build a solver config from the latest measured joint angles.
    q = state.solver.make_configuration({j: state.joints[j] for j in ARM})
    # FK for gripper pose from those angles.
    actual = state.solver.fk(q)

    # Verify Gripper is at the correct location
    position_error = np.linalg.norm(actual[:3, 3] - grasp[:3, 3])
    if position_error > 0.01:
        raise RuntimeError(
            f'Gripper did not reach the grasp position: error {position_error:.4f} m (limit 0.01 m)')
    if actual[:3, 0] @ grasp[:3, 0] < math.cos(math.radians(20)):
        raise RuntimeError('Gripper did not reach the grasp heading')

    # close the jaws around the block
    run_action(state, state.gripper, ['gripper'], [state.node.get_parameter('closed').value], 2)
    # lift the block
    move(state, approach, stage='lift')
    # move the gripper above bin.
    move(state, release, stage='bin transfer')
    # open the jaws to drop the block
    run_action(state, state.gripper, ['gripper'], [state.node.get_parameter('open').value], 2)

# Excutes task
def main():
    rclpy.init()
    # Run on Gazebo's /clock so every timeout is measured in sim time
    node = Node('pick_block', parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        run(configure(node))
    except KeyboardInterrupt:
        pass
    except (RuntimeError, ValueError) as exc:
        node.get_logger().error(f'pick_block failed ({type(exc).__name__}): {exc}')
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
