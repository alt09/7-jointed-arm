
import numpy as np
from Movement import trajectory
from Utils import logger, plot
import constants

def test_trajectory(number_of_tests=100):
    dt = 1.0 / 240.0
    log = logger.RobotLogger()
    success_count = 0
    failed_count = 0
    rng = input("Enter a seed value (or press Enter to use the default seed): ")

    if rng == "":
        rng = constants.Constants.Simulation.SEED 

    rng = int(rng)
    seed = np.random.default_rng(rng)

    for i in range(number_of_tests):

        failed = False  # Flag to track if the current test has failed
        # Define the start and goal joint positions for the trajectory
        q_start = seed.uniform(low=-np.pi, high=np.pi, size=7)  # Random start positions for 7 joints
        q_goal = seed.uniform(low=-np.pi, high=np.pi, size=7)  # Random goal positions for 7 joints
        
        # generate a trajectory from the current joint positions to the goal joint positions
        traj = trajectory.generate_trajectory(
            q_start=np.array(q_start),
            q_goal=np.array(q_goal),
            max_velocity=np.array(constants.Constants.Robot.JOINT_MAX_VELOCITY),  # max velocity for each joint
            max_acceleration=np.array(constants.Constants.Robot.JOINT_MAX_ACCELERATION),  # max acceleration for each joint
            dt=dt
        )

        max_velocities = [np.max(np.abs([vel[i] for vel in [np.abs([point["velocities"].tolist() for point in traj]) ]])) for i in range(7)]
        max_accelerations = [np.max(np.abs([acc[i] for acc in [np.abs([point["accelerations"].tolist() for point in traj]) ]])) for i in range(7)]
        
        for j in range(len(max_velocities)):

            if max_velocities[j] > constants.Constants.Robot.JOINT_MAX_VELOCITY[j]:
                print(f"Warning: Joint {j + 1} exceeded max velocity. Max velocity: {max_velocities[j]}, Allowed: {constants.Constants.Robot.JOINT_MAX_VELOCITY[j]}")
                failed = True
                failed_count += 1
                continue

            if max_accelerations[j] > constants.Constants.Robot.JOINT_MAX_ACCELERATION[j]:
                failed_count += 1
                failed = True
                print(f"Warning: Joint {j + 1} exceeded max acceleration. Max acceleration: {max_accelerations[j]}, Allowed: {constants.Constants.Robot.JOINT_MAX_ACCELERATION[j]}")
                continue

            if np.any(np.abs(q_goal - traj[-1]["positions"]) > 1e-3):
                failed_count += 1
                failed = True
                print(f"Warning: Final position does not match goal position for test {i + 1}. Expected: {q_goal}, Got: {traj[-1]['positions']}")
                continue

        if not failed:
            success_count += 1 

        log.log_tests(
            any1=i,
            any2=q_start.tolist(),
            any3=q_goal.tolist(),
            any4=([point["time"] for point in traj]), # position error
            any5=([point["velocities"].tolist() for point in traj]), # actual velocity 
            any6=([point["accelerations"].tolist() for point in traj]) # additional info
        )

        print(f"Test {i+1}/{number_of_tests} completed.")
    print(seed) #TODO: create a json file to save the seed value, number of tests, and the results of the tests for future reference
    log.close()
    print(f"Trajectory test completed. {success_count}/{number_of_tests} tests passed.")
    print(f"failed tests: {failed_count}")
    plot.test_logger(log.file.name)

                