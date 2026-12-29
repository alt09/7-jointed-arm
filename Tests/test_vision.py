import numpy as np
import pybullet as p
import pybullet_data
from Movement import dodge
from Vision import opencv
from Utils import logger,plot

def test_vision(number_of_tests=8):
    """
    Test the vision functions.
    Args:
        number_of_tests (int): Number of random tests to perform.
    """
    last_q_solution = None
    client = p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, 0)

    log = logger.RobotLogger()
    #p.loadURDF("plane.urdf")  # load the plane
    robot = p.loadURDF("cube.urdf", basePosition=(0, 0, 0), useFixedBase=True)
    can_see = False
    iterations=0
    successful_tests = 0
    Failed_tests = 0

    size = int(np.cbrt(number_of_tests)) # size of the grid to place the spheres in a square pattern
    print(f"Placing {number_of_tests} spheres in a {size:.2f}x{size:.2f} grid.")

        
    for i in range(size):
        for j in range(size):
            for k in range(size):
                r2d2_id = p.loadURDF("sphere2.urdf", basePosition=(j-size/2, i+11, k-size/2), useFixedBase=True)

                print(f"Placing sphere at ({j-size/2}, {i+11}, {k-size/2}), test {iterations + 1}/{number_of_tests}")
                p.stepSimulation()

                viewMatrix1 = p.computeViewMatrixFromYawPitchRoll(
                    cameraTargetPosition = [0.5,0.5,0],
                    distance = 0.1,
                    yaw = 0, 
                    pitch = 0,
                    roll = 0,
                    upAxisIndex = 2
                )

                # Camera 2 Position and Orientation
                viewMatrix2 = p.computeViewMatrixFromYawPitchRoll(
                    cameraTargetPosition=[
                        -0.5,0.5,0
                        ],
                    distance = 0.1,
                    yaw = 0, 
                    pitch = 0,
                    roll = 0,
                    upAxisIndex = 2
                )
                viewMatrix3 = p.computeViewMatrixFromYawPitchRoll(
                    cameraTargetPosition=[
                        0.5,0.5,-0.5
                        ],
                    distance = 0.1,
                    yaw = 0, 
                    pitch = 0,
                    roll = 0,
                    upAxisIndex = 2
                )
                viewMatrix4 = p.computeViewMatrixFromYawPitchRoll(
                    cameraTargetPosition=[
                        -0.5,0.5,-0.5
                        ],
                    distance = 0.1,
                    yaw = 0, 
                    pitch = 0,
                    roll = 0,
                    upAxisIndex = 2
                )
                viewMatrices = [viewMatrix1, viewMatrix2, viewMatrix3, viewMatrix4]
                cam_info = opencv.get_info_from_camera_image(endeffector_info=None, view_matrices=viewMatrices)
                
                last_target_position = None
                last_q_solution, last_target_position,_,is_seeing = dodge.close_to_target(
                    cam_info[0],
                    cam_info[1],
                    cam_info[2],
                    None,
                    last_q_solution,
                    last_target_position,
                    [[0.5,0.5,0],0]
                )
                if isinstance(last_target_position, list) == True:
                    Failed_tests += 1
                    print(f"Failed to detect target. Total failed tests: {Failed_tests}")
                    p.removeBody(r2d2_id)
                else:
                    p.removeBody(r2d2_id)
                    print("last_target_position:", last_target_position)
                    print("ActualTarget position:", np.array([j-size/2, i+11, k-size/2]))
                    can_see = is_seeing is False
                    print(f"Can see target: {can_see}")
                    print(f"is seeing target: {is_seeing}")




                    error = np.linalg.norm(np.array(last_target_position.tolist()) - np.array([j-size/2, i+11, k-size/2])) if last_target_position is not None else None
                    print(f"Error: {error:.4f}" if error is not None else "Error: None")
                    distance = np.linalg.norm(np.array([j-size/2, i+11, k-size/2]) - np.array([0.5,0.5,0]))
                    iterations += 1
                    if last_target_position is None:
                        can_see = False
                    if error < 0.1:
                        successful_tests += 1
                    else:
                        Failed_tests += 1
                    print (f"Successful tests: {successful_tests}, Failed tests: {Failed_tests}")
                    log.log_tests(
                        values = [
                            iterations, #  we can log the test number
                            (last_target_position.tolist() if last_target_position is not None else [0,0,0]),  # Log the Vision position 
                            error,  # Log the error 
                            distance,  # Log the distance 
                            can_see,  
                            [j-size/2, i+11, k-size/2],
                            successful_tests,
                            Failed_tests,
                        ]
                    )
    print(f"Total Successful tests: {successful_tests}, Total Failed tests: {Failed_tests}")
    log.close()
    plot.test_logger(log.file.name)
