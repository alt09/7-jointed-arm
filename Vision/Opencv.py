import cv2
import numpy as np
import pybullet as p
import math
from Utils import utils
import constants

def get_info_from_camera_image(endeffector_info, viewMatrix1=None, viewMatrix2=None, viewMatrix3=None, viewMatrix4=None):
    """
    Gets the view matrices, projection matrix, and RGBA images from two cameras based on the end effector's position and orientation.
    Args:
        endeffector_info (list): A list containing the end effector's position and orientation.
        viewMatrix1 (list, optional): The view matrix of the first camera. If provided, it will be used directly. If not provided, it will be computed based on the end effector's position and orientation.
        viewMatrix2 (list, optional): The view matrix of the second camera. If provided, it will be used directly. If not provided, it will be computed based on the end effector's position and orientation.
        viewMatrix3 (list, optional): The view matrix of the third camera. If provided, it will be used directly. If not provided, it will be computed based on the end effector's position and orientation.
        viewMatrix4 (list, optional): The view matrix of the fourth camera. If provided, it will be used directly. If not provided, it will be computed based on the end effector's position and orientation.
    Returns:
        tuple: A tuple containing the view matrices for both cameras, the projection matrix, and the RGBA images from both cameras.
    """
    if endeffector_info is not None:

        viewMatrix1, viewMatrix2, viewMatrix3, viewMatrix4 = get_view_matrix(endeffector_info)

    projectionMatrix = get_projection_matrix()
    img_arr1, img_arr2, img_arr3, img_arr4 = get_camera_images(viewMatrix1, viewMatrix2,viewMatrix3, viewMatrix4, projectionMatrix)
    rgba_img1 = extract_rgba_image(img_arr1)
    rgba_img2 = extract_rgba_image(img_arr2)
    rgba_img3 = extract_rgba_image(img_arr3)
    rgba_img4 = extract_rgba_image(img_arr4)

    return viewMatrix1, viewMatrix2, viewMatrix3, viewMatrix4, projectionMatrix, rgba_img1, rgba_img2, rgba_img3, rgba_img4

def calculate_camera_position(link_info, offset):
    """
    Calculates the camera position based on the link's position and orientation, with an optional offset.
    Args:
        link_info (list): A list containing the link's position and orientation.
        offset (list): A list of 3 values representing the offset [x, y, z] to be applied to the camera position.
    Returns:
        list: A list of 3 values representing the calculated camera position [x, y, z].
        list: A list of 3 values representing the calculated camera orientation as a yaw, pitch, and roll.
    """
    camera_position, camera_orientation = p.multiplyTransforms(
        link_info[0],
        link_info[4],
        offset,
        [0, 0, 0, 1]
    )

    return camera_position, utils.Yaw_pitch_roll_from_quaternion(camera_orientation)

def get_view_matrix(endeffector_info):
    """
    Computes the view matrices for two cameras based on the end effector's position and orientation.
    Args:
        endeffector_info (list): A list containing the end effector's position and orientation.
    Returns:
        tuple: A tuple containing the view matrices for the two cameras.
    """
    camera_position1, camera_orientation1 = calculate_camera_position(endeffector_info, constants.Constants.Camera.CAMERA_OFFSET_1)
    camera_position2, camera_orientation2 = calculate_camera_position(endeffector_info, constants.Constants.Camera.CAMERA_OFFSET_2)
    camera_position3, camera_orientation3 = calculate_camera_position(endeffector_info, constants.Constants.Camera.CAMERA_OFFSET_3)
    camera_position4, camera_orientation4 = calculate_camera_position(endeffector_info, constants.Constants.Camera.CAMERA_OFFSET_4)
    
    # Camera 1 Position and Orientation 
    viewMatrix1 = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition = camera_position1,
        distance = 0.1,
        yaw = camera_orientation1[0], # RAD to DEG
        pitch = camera_orientation1[1],
        roll = camera_orientation1[2],
        upAxisIndex = 2
    )

    # Camera 2 Position and Orientation
    viewMatrix2 = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=camera_position2,
        distance = 0.1,
        yaw = camera_orientation2[0], # RAD to DEG
        pitch = camera_orientation2[1],
        roll = camera_orientation2[2],
        upAxisIndex = 2
    )

    # Camera 3 Position and Orientation
    viewMatrix3 = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=camera_position3,
        distance = 0.1,
        yaw = camera_orientation3[0], # RAD to DEG
        pitch = camera_orientation3[1],
        roll = camera_orientation3[2],
        upAxisIndex = 2
    )

    # Camera 4 Position and Orientation
    viewMatrix4 = p.computeViewMatrixFromYawPitchRoll(
        cameraTargetPosition=camera_position4,
        distance = 0.1,
        yaw = camera_orientation4[0], # RAD to DEG
        pitch = camera_orientation4[1],
        roll = camera_orientation4[2],
        upAxisIndex = 2
    )
    p.addUserDebugLine(
        lineFromXYZ=camera_position1,
        lineToXYZ=camera_position1 + np.array([1, 1, 1]),
        lineColorRGB=[1, 0, 0],
        lineWidth=2
    )

    p.addUserDebugLine(
        lineFromXYZ=camera_position2,
        lineToXYZ=camera_position2 + np.array([1, 1, 1]),
        lineColorRGB=[0, 0, 1],
        lineWidth=2
    )

    p.addUserDebugLine(
        lineFromXYZ=camera_position3,
        lineToXYZ=camera_position3 + np.array([1, 1, 1]),
        lineColorRGB=[0, 1, 0],
        lineWidth=2
    )

    p.addUserDebugLine(
        lineFromXYZ=camera_position4,
        lineToXYZ=camera_position4 + np.array([1, 1, 1]),
        lineColorRGB=[1, 1, 0],
        lineWidth=2
    )

    return viewMatrix1, viewMatrix2, viewMatrix3, viewMatrix4

def get_projection_matrix():
    """
    Computes the projection matrix for both cameras based on the camera's field of view and aspect ratio
    Returns:
        list: The projection matrix used for both cameras.
    """

    # Compute the projection matrix for both cameras
    projectionMatrix = p.computeProjectionMatrixFOV(
        fov = constants.Constants.Camera.FOV,
        aspect = constants.Constants.Camera.WIDTH/constants.Constants.Camera.HEIGHT,
        nearVal=0.1,
        farVal=100.0
    )

    return projectionMatrix

def get_camera_images(viewMatrix1, viewMatrix2, viewMatrix3, viewMatrix4, projectionMatrix, endeffector_info=None):
    """
    Captures images from four cameras based on their view matrices and the projection matrix.
    Args:
        viewMatrix1 (list): The view matrix of the first camera.
        viewMatrix2 (list): The view matrix of the second camera.
        viewMatrix3 (list): The view matrix of the third camera.
        viewMatrix4 (list): The view matrix of the fourth camera.
        projectionMatrix (list): The projection matrix used for all cameras.
        endeffector_info (list, optional): A list containing the end effector's position and orientation. 
            If provided, it will be used to compute the view matrices for both cameras. If not provided, the view matrices must be provided directly.
    Returns:
        tuple: A tuple containing the images captured from both cameras.
    """
    # If endeffector_info is provided, compute the view matrices for both cameras
    if viewMatrix1 is None and viewMatrix2 is None and viewMatrix3 is None and viewMatrix4 is None:
       
        viewMatrix1, viewMatrix2, viewMatrix3, viewMatrix4 = get_view_matrix(endeffector_info)
   
    # Get camera images from both cameras
    img_arr1 = p.getCameraImage(
        constants.Constants.Camera.WIDTH,
        constants.Constants.Camera.HEIGHT,
        viewMatrix=viewMatrix1,
        projectionMatrix=projectionMatrix,
        renderer=p.ER_BULLET_HARDWARE_OPENGL
    )

    img_arr2 = p.getCameraImage(
        constants.Constants.Camera.WIDTH, constants.Constants.Camera.HEIGHT,
        viewMatrix=viewMatrix2,
        projectionMatrix=projectionMatrix,
        renderer=p.ER_BULLET_HARDWARE_OPENGL
    )
    img_arr3 = p.getCameraImage(
        constants.Constants.Camera.WIDTH, constants.Constants.Camera.HEIGHT,
        viewMatrix=viewMatrix3,
        projectionMatrix=projectionMatrix,
        renderer=p.ER_BULLET_HARDWARE_OPENGL
    )
    img_arr4 = p.getCameraImage(
        constants.Constants.Camera.WIDTH, constants.Constants.Camera.HEIGHT,
        viewMatrix=viewMatrix4,
        projectionMatrix=projectionMatrix,
        renderer=p.ER_BULLET_HARDWARE_OPENGL
    )

    return img_arr1, img_arr2, img_arr3, img_arr4

def extract_rgba_image(img_arr):
    """
    Extracts the RGBA image from the camera image array.
    Args:
        img_arr (tuple): The camera image array returned by pybullet's getCameraImage function.
    Returns:
        numpy.ndarray: The extracted RGBA image as a NumPy array.
    """

    rgba_img = np.reshape(img_arr[2], (constants.Constants.Camera.HEIGHT, constants.Constants.Camera.WIDTH, 4)).astype(np.uint8)
    
    return rgba_img

def show_center_of_mass(endeffector_info, lower_color, upper_color):
    """
    Displays the center of mass of a red object in the images captured from two cameras based on the end effector's position and orientation.
    Args:
        endeffector_info (list): A list containing the end effector's position and orientation.
        lower_color (list): The lower bound of the color range for object detection in HSV format.
        upper_color (list): The upper bound of the color range for object detection in HSV format.
    """
    rgba_img1 = extract_rgba_image(
        get_camera_images(
            viewMatrix1 = None,
            viewMatrix2 = None,
            viewMatrix3 = None,
            viewMatrix4 = None,
            projectionMatrix = get_projection_matrix(),
            endeffector_info = endeffector_info
            )[0]
        )
    
    rgba_img2 = extract_rgba_image(
        get_camera_images(
            viewMatrix1 = None,
            viewMatrix2 = None,
            viewMatrix3 = None,
            viewMatrix4 = None,
            projectionMatrix = get_projection_matrix(),
            endeffector_info = endeffector_info
            )[1]
        )
    rgba_img3 = extract_rgba_image(
        get_camera_images(
            viewMatrix1 = None,
            viewMatrix2 = None,
            viewMatrix3 = None,
            viewMatrix4 = None,
            projectionMatrix = get_projection_matrix(),
            endeffector_info = endeffector_info
            )[2]
        )
    rgba_img4 = extract_rgba_image(
        get_camera_images(
            viewMatrix1 = None,
            viewMatrix2 = None,
            viewMatrix3 = None,
            viewMatrix4 = None,
            projectionMatrix = get_projection_matrix(),
            endeffector_info = endeffector_info
            )[3]
        )
    
    center_of_mass(rgba_img1, lower_color, upper_color, "Left")
    center_of_mass(rgba_img2, lower_color, upper_color, "Right")
    center_of_mass(rgba_img3, lower_color, upper_color, "Front")
    center_of_mass(rgba_img4, lower_color, upper_color, "Back")

def moments(rgba_img,lower_color,upper_color):
    """
    Computes the moments of a binary mask created from the input RGBA image based on the specified color range.
    Args:
        rgba_img (numpy.ndarray): The RGBA image from the camera.
        lower_color (list): The lower bound of the color range for object detection in HSV format.
        upper_color (list): The upper bound of the color range for object detection in HSV format.
    Returns:
        dict: A dictionary containing the moments of the binary mask.
    """

    bgr_img = cv2.cvtColor(rgba_img, cv2.COLOR_RGBA2BGR)
    hsv = cv2.cvtColor(bgr_img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(lower_color), np.array(upper_color))    

    M = cv2.moments(mask)

    return M

def center_of_mass(rgba_img, lower_color,upper_color, LoR):
    """
    Finds the center of mass of a red object in the image.
    Args:
        rgba_img (numpy.ndarray): The RGBA image from the camera.
        lower_color (list): The lower bound of the color range for object detection in HSV format.
        upper_color (list): The upper bound of the color range for object detection in HSV format.
        LoR (str): A string indicating whether the image is from the left or right camera.
    """

    bgr_img = cv2.cvtColor(rgba_img, cv2.COLOR_RGBA2BGR)
    hsv = cv2.cvtColor(bgr_img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(lower_color), np.array(upper_color))

    M = cv2.moments(mask)

    if M["m00"] != 0:

        cX = int(M["m10"] / M["m00"])
        cY = int(M["m01"] / M["m00"])
        #print(f"Detected red object at ({cX}, {cY})")

        cv2.circle(bgr_img, (cX, cY), 5, (0, 255, 0), -1)
    if LoR == "Left":

        cv2.imshow("Camera Feed 1", bgr_img)

    if LoR == "Right":

        cv2.imshow("Camera Feed 2", bgr_img)

    if cv2.waitKey(1) & 0xFF == ord('q'):

        return None

def target_3d_pose(view_matrix_1,view_matrix_2,view_matrix_3,view_matrix_4,projectionMatrix,rgba_img1,rgba_img2,rgba_img3,rgba_img4,lower_color,upper_color): 
    """
    Computes the 3D position of a target object based on its 2D positions in two camera images (in the Camera coordinate system).
    Args:
        view_matrix_1 (list): The view matrix of the first camera.
        view_matrix_2 (list): The view matrix of the second camera.
        projectionMatrix (list): The projection matrix used for both cameras.
        rgba_img1 (numpy.ndarray): The RGBA image from the first camera.
        rgba_img2 (numpy.ndarray): The RGBA image from the second camera.
        lower_color (list): The lower bound of the color range for object detection in HSV format.
        upper_color (list): The upper bound of the color range for object detection in HSV format.
    Returns:
        tuple: A tuple containing the 3D position of the target object (in the Camera coordinate system) and the triangulation error.
        the triangulation error is the distance between the two rays from the cameras to the target object, which indicates the accuracy of the triangulation.
        (The third element of the tuple is the 3D position of the target object in the world coordinate system.)
    """

    M1=moments(rgba_img1, lower_color, upper_color)
    M2=moments(rgba_img2, lower_color, upper_color)
    M3=moments(rgba_img3, lower_color, upper_color)
    M4=moments(rgba_img4, lower_color, upper_color)

    moments_list = [M1, M2, M3, M4]
    view_matrices = [view_matrix_1, view_matrix_2, view_matrix_3, view_matrix_4]
    camera_positions = []
    ray_directions = []
    
    for i in range(len(moments_list)):   
        
        if moments_list[i]["m00"] == 0:
    
            print(f"No object detected in camera {i+1}")
            view_matrices[i] = None
            moments_list[i] = None

        if moments_list[i] is not None:

            u = moments_list[i]["m10"] / moments_list[i]["m00"]
            v = moments_list[i]["m01"] / moments_list[i]["m00"]
            C = camera_pose_from_view_matrix(view_matrices[i])[0]
            D = pixel_to_world_ray(u, v, view_matrices[i], projectionMatrix, constants.Constants.Camera.WIDTH, constants.Constants.Camera.HEIGHT)
            camera_positions.append(C)
            ray_directions.append(D)

    target_position = multi_ray_least_squares(camera_positions, ray_directions)
    print("Target position:", target_position)
    return target_position

def camera_pose_from_view_matrix(viewMatrix):
    """
    Computes the camera position and rotation matrix from the view matrix.
    Args:
        viewMatrix (list): The view matrix of the camera.
    Returns:
        tuple: A tuple containing the camera position (C) and rotation matrix (R).
    """

    view = np.array(viewMatrix, dtype=float).reshape((4, 4), order='F')

    camera_to_world = np.linalg.inv(view)

    C = camera_to_world[:3, 3]
    R = camera_to_world[:3, :3]

    return C, R

def pixel_to_world_ray(u,v,view_matrix,projection_matrix,width,height):
    """
    Computes the world ray direction from a pixel coordinate in the image.
    Args:
        u (float): The x-coordinate of the pixel in the image.
        v (float): The y-coordinate of the pixel in the image.
        view_matrix (list): The view matrix of the camera.
        projection_matrix (list): The projection matrix used for the camera.
        width (int): The width of the image in pixels.
        height (int): The height of the image in pixels.
    Returns:
        numpy.ndarray: A 3D unit vector representing the direction of the ray in world coordinates
    """
    
    x_ndc = (2.0 * u) / width - 1.0
    y_ndc = 1.0 - (2.0 * v) / height

    clip_space_point = np.array([x_ndc, y_ndc, -1.0, 1.0])

    P = np.array(projection_matrix, dtype=float).reshape((4, 4), order='F')
    V = np.array(view_matrix, dtype=float).reshape((4, 4), order='F')

    inv_projection = np.linalg.inv(P)

    camera_point = inv_projection @ clip_space_point
    camera_point /= camera_point[3]

    inv_view = np.linalg.inv(V)
    world_point = inv_view @ np.array([camera_point[0], camera_point[1], camera_point[2], 1.0])
    world_point /= world_point[3]

    camera_position = inv_view[:3, 3]

    ray = world_point[:3] - camera_position
    ray /= np.linalg.norm(ray)

    return ray

def multi_ray_least_squares(camera_positions, ray_directions):
    """
    Computes the least squares intersection point of multiple rays defined by their camera positions and ray directions.
    Args:
        camera_positions (list): A list of camera positions (numpy arrays) in 3D space.
        ray_directions (list): A list of ray directions (numpy arrays) corresponding to each camera position.
    Returns:
        numpy.ndarray: The least squares intersection point of the rays in 3D space.
    """
    A = np.zeros((3, 3))
    b = np.zeros(3)

    I = np.eye(3)

    for C, D in zip(camera_positions, ray_directions):

        D = D / np.linalg.norm(D)

        projection_matrix = I - np.outer(D, D)

        A += projection_matrix
        b += projection_matrix @ C

    if np.linalg.cond(A) > 1e10:
        
        return None
    
    intersection_point = np.linalg.solve(A, b)

    return intersection_point # Man pressing tab in vs code should be consider cheating I JUST TIPED THE NAME OF THE FUNCTION AND IT COMPLETED IT FOR ME
