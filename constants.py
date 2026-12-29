import numpy as np


class Constants:

    class Simulation:
        SEED = 56  # Default seed value (because of luffy)
        ENABLE_SIMULATION = False # enable or disable the simulation, if set to False, the tests will run
        KIND_OF_TEST = 'vision' # 'kinematics' or 'vision' or 'trajectory'
        
        NUMBER_OF_TESTS = {
            'kinematics': 10000,
            'vision': 125,
            'trajectory': 100
        }.get(KIND_OF_TEST, 100)  # default to 100 tests if the kind of test is not recognized

    class Camera:

        WIDTH = 640 # width of the camera image
        HEIGHT = 480 # height of the camera image
        FOV = 35 # Field of View in degrees
        DETECT_COLOR_MAX = [0, 0, 255]  # Bright color for detection
        DETECT_COLOR_MIN = [0, 0, 55]   # Dark color for detection
        CAMERA_OFFSET_1 = [0,0,-0.2] # Offset for the first camera relative to the end effector
        CAMERA_OFFSET_2 = [1,0,-0.2] # Offset for the second camera relative to the end effector
        CAMERA_OFFSET_3 = [-1,0,-0.2] # Offset for the third camera relative to the end effector
        CAMERA_OFFSET_4 = [0,1,-0.2] # Offset for the fourth camera relative to the end effector
        NUMBER_OF_CAMERAS = 4 # Number of cameras used for detection
    class Robot:

        ARM_BASE_POSITION = [0, 0, 0] # Base positions for the robot
        R2D2_BASE_POSITION = [0, 6, 0] # Base positions for the R2D2 robot
        END_EFFECTOR_LINK_INDEX = 6 # Index of the end effector link in the robot's URDF model

        JOINT_ORIGINS = np.array([ 
            [0.0,  0.0,  0.613788085],
            [0.0, -0.345, 0.0],
            [0.323, 0.0, 0.0],
            [0.37, 0.0, 3.646211915],
            [0.335, 0.0, -3.646211915],
            [0.0, -0.345, 0.0],
            [0.0, 0.0, -0.613788085]
        ]) # Joint origins for the robot's joints in 3D space

        JOINT_AXES = np.array([
            [0, 0, 1],
            [0, 1, 0],
            [1, 0, 0],
            [1, 0, 0],
            [1, 0, 0],
            [0, 1, 0],
            [0, 0, 1]
        ]) # Joint axes for the robot's joints in 3D space

        JOINT_MIN = np.array([
            -3.124,
            -3.124,
            -3.124,
            -3.124,
            -3.124,
            -3.124,
            -3.124
        ]) # Minimum joint angles

        JOINT_MAX = np.array([
            3.124,
            3.124,
            3.124,
            3.124,
            3.124,
            3.124,
            3.124
        ]) # Maximum joint angles

        JOINT_MAX_VELOCITY = np.array([
            1.0,
            1.0,
            1.0,
            1.0,
            1.0,
            1.0,
            1.0
        ]) # Maximum joint velocities

        JOINT_MAX_ACCELERATION = np.array([
            1.0,
            1.0,
            1.0,
            1.0,
            1.0,
            1.0,
            1.0
        ]) # Maximum joint accelerations
        
        TARGET_SEPARATION = 0.01 # Separation in meters between the target and the end effector when the end effector is at the target position

        DESIRED_SETTLING_TIME = 0.2 # Desired settling time in seconds for the end effector to reach the target position

        DAMPING_RATIO = 1 # Damping ratio for the end effector's motion to the target position

        NATURAL_FREQUENCY = 4.0 / (DAMPING_RATIO * DESIRED_SETTLING_TIME) # Natural frequency for the end effector's motion to the target position

        DT = 1.0 / 240.0  # Simulation time step

    class logger:

        REAL_SIM_COLUMS = [
            "time",
            "joint",
            "desired_position",
            "actual_position",
            "position_error",
            "actual_velocity",
            "additional_info",
            "target_position"
        ]

        VISION_TEST_COLUMS = [
            "elapsed",
            "iterations",
            "target_position",
            "error",
            "distance",
            "can_see",
            "actual_target_position",
            "successful_tests",
            "failed_tests"
        ]

        TRAJECTORY_TEST_COLUMS = [
            "elapsed",
            "test_number",
            "q_current",
            "q_goal",
            "time_passed",
            "velocities",
            "accelerations",
            "successful_tests",
            "failed_tests"
        ]

        KINEMATICS_TEST_COLUMS = [
            "elapsed",
            "test_number",
            "pose_error",
            "orientation_error",
            "target_orientation",
            "position_solution",
            "target_position",
            "successful_tests",
            "failed_tests",
            "max_iterations_reached"
        ]

