import numpy as np
from Movement import kinematics
from Utils import logger, plot, utils
from constants import Constants

def test_kinematics(number_of_tests=10):
    """
    Test the kinematics functions.
    Args:
        number_of_tests (int): Number of random tests to perform.
    """
    log = logger.RobotLogger()
    success_count = 0
    failed_count = 0
    max_iterations_reachead = 0

    rng = input("Enter a seed value (or press Enter to use the default seed): ")

    if rng == "":
        rng = Constants.Simulation.SEED  

    rng = int(rng)
    seed = np.random.default_rng(rng)

    for i in range(number_of_tests):
        # Generate a random 3D position inside a sphere of radius 7 meters
        direction = seed.normal(size=3)
        direction /= np.linalg.norm(direction)

        radius = 7 * seed.random() ** (1 / 3)

        random_3d_pose = (direction * radius).tolist()

        yaw, pitch, roll = seed.uniform(-np.pi, np.pi, size=3)

        random_orientation = utils.rpy_rotation(roll, pitch, yaw)

        q_solution = kinematics.inverse_kinematics(random_3d_pose, random_orientation,max_iterations=1001)

        if q_solution[1] == 1001 :

            print(f"Test {i + 1}: IK did not converge after {q_solution[1]} iterations.")
            print(f"Expected: {random_3d_pose}, Got: {kinematics.forward_kinematics(q_solution[0])[0][:3, 3].tolist()}")

            max_iterations_reachead += 1

            continue

        position_solution = kinematics.forward_kinematics(q_solution[0])[0][:3, 3] # Extract the position from the transformation matrix

        pose_error = utils.pose_error(kinematics.forward_kinematics(q_solution[0])[0], random_3d_pose, random_orientation)
        orientation_error = np.linalg.norm(pose_error.tolist()[3:6])  # Calculate the Euclidean norm of the orientation error
        pose_error = np.linalg.norm(pose_error.tolist()[0:3])  # Calculate the Euclidean norm of the position error
        
        if pose_error < 1e-3 and orientation_error < 1e-3:
            print(f"Test {i + 1}: Success")
            success_count += 1

        else:
            print(f"Test {i + 1}: Failure")
            print(f"Expected: {random_3d_pose}, Got: {position_solution}")

        log.log_tests(values = [
            i, # Log the test number
            pose_error,  # Log the pose error 
            orientation_error,  # Log the orientation error 
            [yaw, pitch, roll],  # Log the random orientation 
            position_solution.tolist(), # Log the position solution
            random_3d_pose, # Log the random 3D pose
            success_count, # Log the number of successful tests
            failed_count, # Log the number of failed tests
            max_iterations_reachead # Log the number of tests where max iterations were reached
        ])


        print("--------------------------------------------------")
        print(f"Total Successes: {success_count}/{number_of_tests}")
        print(f"Total Failed: { failed_count}/{number_of_tests}")
        print(f"Total Max Iterations Reached: {max_iterations_reachead}/{number_of_tests}")

    log.close()

    print("Simulation ended. Generating plots...")
    plot.test_logger(log.file.name, rng)  # Pass the seed value to the plot function
