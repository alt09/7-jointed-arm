import cv2
import numpy as np
import pybullet as p
import math
from Utils import utils
import constants
def get_info_from_camera_image(endeffector_info, viewMatrix1=None, viewMatrix2=None):
    """
    Gets the view matrices, projection matrix, and RGBA images from two cameras based on the end effector's position and orientation.
    Args:
        endeffector_info (list): A list containing the end effector's position and orientation.
        viewMatrix1 (list, optional): The view matrix of the first camera. If provided, it will be used directly. If not provided, it will be computed based on the end effector's position and orientation.
        viewMatrix2 (list, optional): The view matrix of the second camera. If provided, it will be used directly. If not provided, it will be computed based on the end effector's position and orientation.
    Returns:
        tuple: A tuple containing the view matrices for both cameras, the projection matrix, and the RGBA images from both cameras.
    """
    if endeffector_info is not None:

        viewMatrix1, viewMatrix2 = get_view_matrix(endeffector_info)

    projectionMatrix = get_projection_matrix()
    img_arr1, img_arr2 = get_camera_images(viewMatrix1, viewMatrix2, projectionMatrix)
    rgba_img1 = extract_rgba_image(img_arr1)
    rgba_img2 = extract_rgba_image(img_arr2)

    return viewMatrix1, viewMatrix2, projectionMatrix, rgba_img1, rgba_img2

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

    return viewMatrix1, viewMatrix2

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

def get_camera_images(viewMatrix1, viewMatrix2, projectionMatrix, endeffector_info=None):
    """
    Captures images from two cameras based on their view matrices and the projection matrix.
    Args:
        viewMatrix1 (list): The view matrix of the first camera.
        viewMatrix2 (list): The view matrix of the second camera.
        projectionMatrix (list): The projection matrix used for both cameras.
        endeffector_info (list, optional): A list containing the end effector's position and orientation. 
            If provided, it will be used to compute the view matrices for both cameras. If not provided, the view matrices must be provided directly.
    Returns:
        tuple: A tuple containing the images captured from both cameras.
    """
    # If endeffector_info is provided, compute the view matrices for both cameras
    if viewMatrix1 is None and viewMatrix2 is None:
       
        viewMatrix1, viewMatrix2 = get_view_matrix(endeffector_info)
   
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

    return img_arr1, img_arr2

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
            projectionMatrix = get_projection_matrix(),
            endeffector_info = endeffector_info
            )[0]
        )
    
    rgba_img2 = extract_rgba_image(
        get_camera_images(
            viewMatrix1 = None,
            viewMatrix2 = None,
            projectionMatrix = get_projection_matrix(),
            endeffector_info = endeffector_info
            )[1]
        )
    
    center_of_mass(rgba_img1, lower_color, upper_color, "Left")
    center_of_mass(rgba_img2, lower_color, upper_color, "Right")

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

def test_new_cameras(rgba_img):
    """
    Tests the new cameras by displaying their feeds.
    Args:
        rgba_img (numpy.ndarray): The RGBA image from the camera.
    """

    bgr_img = cv2.cvtColor(rgba_img, cv2.COLOR_RGBA2BGR)
    cv2.imshow("Camera Feed 2", bgr_img)

    if cv2.waitKey(1) & 0xFF == ord('q'):

        return None

def target_3d_pose(view_matrix_1,view_matrix_2,projectionMatrix,rgba_img1,rgba_img2,lower_color,upper_color): 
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

    if M1["m00"] != 0 and M2["m00"] != 0:

        u1 = M1["m10"] / M1["m00"]
        v1 = M1["m01"] / M1["m00"]
        
        C1 = camera_pose_from_view_matrix(view_matrix_1)[0]
        C2 = camera_pose_from_view_matrix(view_matrix_2)[0]

        u2 = M2["m10"] / M2["m00"]
        v2 = M2["m01"] / M2["m00"]

        D1 = pixel_to_world_ray(u1, v1, view_matrix_1, projectionMatrix, constants.Constants.Camera.WIDTH, constants.Constants.Camera.HEIGHT)
        D2 = pixel_to_world_ray(u2, v2, view_matrix_2, projectionMatrix, constants.Constants.Camera.WIDTH, constants.Constants.Camera.HEIGHT)

        w0 = C1 - C2

        a = np.dot(D1, D1)
        b = np.dot(D1, D2)
        c = np.dot(D2, D2)  
        d = np.dot(D1, w0)
        e = np.dot(D2, w0)

        denominator = a * c - b * b

        if abs(denominator) < 1e-8:

            return None
        
        t = (b * e - c * d) / denominator
        s = (a * e - b * d) / denominator

        point1 = C1 + t * D1
        point2 = C2 + s * D2
        target_position = (point1 + point2) / 2
        triangulation_error = np.linalg.norm(point1 - point2)

        return target_position, triangulation_error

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