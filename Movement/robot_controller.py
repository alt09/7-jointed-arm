from Movement import kinematics
from Utils import pid, utils
from Vision import opencv
import pybullet as p
import math
import constants
import numpy as np

def get_end_effector_state(arm_id):
    """
    Returns the current position of the end effector of the robotic arm.
    Args:
        arm_id (int): The ID of the robotic arm in the PyBullet simulation.
    Returns:
        list: A list containing the position [x, y, z], yaw, pitch, roll, and quaternion of the end effector.
    """

    end_effector_state = p.getLinkState(arm_id, constants.Constants.Robot.END_EFFECTOR_LINK_INDEX)
    quaternion = end_effector_state[5]  # Get the orientation of the end effector

    yaw, pitch, roll = utils.Yaw_pitch_roll_from_quaternion(quaternion)

    # Calculate the forward kinematics to find the position of the end effector
    end_effector_info = [end_effector_state[4],yaw,pitch,roll,quaternion]  # Position is at index 4
    
    return end_effector_info

def auto_aim(target_3Dposition,view_matrices):
    """
    Returns the yaw, pitch, and roll angles needed to aim at a target 3D position from the average camera pose.
    Args:
        target_3Dposition (list): A list of 3 coordinates [x, y, z] representing the target position in 3D space.
        view_matrices (list): A list of view matrices for the cameras.
    """

    avg_camera_pose = (opencv.camera_pose_from_view_matrix(view_matrices[0])[0] + opencv.camera_pose_from_view_matrix(view_matrices[1])[0]) / 2  # Get the average camera pose from the two view matrices
    d = target_3Dposition - avg_camera_pose  # Calculate the direction vector from the average camera position to the target position
    target_yaw = math.atan2(d[0], d[1])  # Calculate the yaw angle
    target_pitch = math.atan2(d[2], math.sqrt(d[0] ** 2 + d[1] ** 2))  # Calculate the pitch angle
    target_yaw = (target_yaw + math.pi) % (2 * math.pi) - math.pi
    target_pitch = (target_pitch + math.pi) % (2 * math.pi) - math.pi

    return target_yaw, target_pitch




def stay(arm_id):
    """
    Keeps the robotic arm in its current position.
    Args:
        arm_id (int): The ID of the robotic arm in the PyBullet simulation.
    """
    
    for i in range(constants.Constants.Robot.END_EFFECTOR_LINK_INDEX+1):

        set_joint_velocities(i, 0, arm_id)
        p.stepSimulation()




def go_to_PD(arm_id, last_q_solution,target_velocity=[0.0]*7):
    """
    Moves the robotic arm to a target position using a PD controller.
    Args:
        arm_id (int): The ID of the robotic arm in the PyBullet simulation.
        last_q_solution (list): The last known joint angles of the robotic arm.
    """
    current_joint_positions = get_current_joint_positions(arm_id)
    
    effective_inertias = calculate_effective_inertias(arm_id, current_joint_positions)

    if last_q_solution is not None:
        for joint_index, I_eff in enumerate(effective_inertias):
            set_joint_position_PD(joint_index, last_q_solution[joint_index], arm_id, I_eff, target_velocity[joint_index])
            p.stepSimulation()


def get_current_joint_positions(arm_id):
    """
    Returns the current joint positions of the robotic arm.
    Args:
        arm_id (int): The ID of the robotic arm in the PyBullet simulation.
    Returns:
        list: A list of current joint positions for the robotic arm.
    """

    return [p.getJointState(arm_id, i)[0] for i in range(p.getNumJoints(arm_id))]

def set_joint_position_PD(joint_index, target_position, arm_id, I_eff,target_velocity=0.0):
    """
    Sets the position of a specific joint in the robotic arm using a PD controller.
    Args:
        joint_index (int): The index of the joint to be set.
        target_position (float): The target position for the joint in radians.
        arm_id (int): The ID of the robotic arm in the PyBullet simulation.
        I_eff (float): The effective inertia of the joint.
    """

    current_position, current_velocity,_ ,__ = p.getJointState(arm_id, joint_index)

    control_torque = pid.calculate_torque(I_eff, target_position, target_velocity, current_position, current_velocity)

    p.setJointMotorControl2(
        arm_id,
        joint_index,
        p.TORQUE_CONTROL,
        force=control_torque
    )

def set_joint_velocities(joint_index, target_velocity, arm_id):
    """
    Sets the velocity of a specific joint in the robotic arm.
    Args:
        joint_index (int): The index of the joint to be set.
        target_velocity (float): The target velocity for the joint in radians/second.
        arm_id (int): The ID of the robotic arm in the PyBullet simulation.
    """

    p.setJointMotorControl2(
        arm_id,
        joint_index,
        p.VELOCITY_CONTROL,
        targetVelocity=target_velocity,
        force=1000
    )

def calculate_effective_inertias(arm_id, joint_positions):
    """
    Calculates the effective inertia of a specific joint in the robotic arm.
    Args:
        arm_id (int): The ID of the robotic arm in the PyBullet simulation.
        joint_positions (list): A list of current joint angles for the robotic arm.
        joint_index (int): The index of the joint for which to calculate the effective inertia.
    Returns:
        float: The effective inertia of the specified joint.
    """
    mass_matrix = np.array(
        p.calculateMassMatrix(arm_id, joint_positions)
    )
    return np.diag(mass_matrix)