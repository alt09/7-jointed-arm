import ast
import pandas as pd

import matplotlib.pyplot as plt
import numpy as np

def test_logger(log_file, succesful_tests=None, kind='all'):
    """
    Plots the joint data from the log file.
    and generates plots for position, error, and joint data.
    Args:
        log_file (str): Path to the log file.
    """
    # Read the log file into a pandas DataFrame
    data = pd.read_csv(log_file)

    if kind == 'vision' or kind == 'all':

        position_vision = data['desired_position']
        position_3d = position_vision.apply(eval)
        # only use when position_vision is not None
        target_position_3d = data['target_position'].apply(eval)
        target_position_3d = target_position_3d[target_position_3d.notnull()]


        x_position = position_3d.apply(lambda p: p[0])
        y_position = position_3d.apply(lambda p: p[1])
        z_position = position_3d.apply(lambda p: p[2])

        plt.figure(figsize=(10, 6))
        plt.plot(data['joint'], x_position, label='Vision X Position')
        plt.plot(data['joint'], y_position, label='Vision Y Position')
        plt.plot(data['joint'], z_position, label='Vision Z Position')
        plt.plot(data['joint'], target_position_3d.apply(lambda p: p[0]), label='Target X Position', linestyle='--', color='blue')
        plt.plot(data['joint'], target_position_3d.apply(lambda p: p[1]), label='Target Y Position', linestyle='--', color='orange')
        plt.plot(data['joint'], target_position_3d.apply(lambda p: p[2]), label='Target Z Position', linestyle='--', color='green')
        plt.title('Vision Position vs iteration')
        plt.xlabel('iteration')
        plt.ylabel('Vision Position (m)')
        plt.legend()
        plt.grid()
        plt.savefig("Media/Test/Vision/Vision_Position_vs_iteration.png")  # Save the figure as a PNG file
        plt.show()

        plt.figure(figsize=(10, 6))
        plt.plot(data['joint'], data['position_error'], label='Vision Position Error')
        plt.title('Vision Position Error vs iteration')
        plt.xlabel('iteration')
        plt.ylabel('Position Error (m)')
        plt.legend()
        plt.grid()
        plt.savefig("Media/Test/Vision/Vision_Position_Error_vs_iteration.png")  # Save the figure as a PNG file
        plt.show()


        plt.figure(figsize=(10, 6))
        plt.plot(data['actual_velocity'], data['position_error'], label='Vision distance Error')
        plt.title('distance away of the camera from the target vs Pose error')
        plt.xlabel('Distance from target (m)')
        plt.ylabel('Position Error (m)') 
        plt.legend()
        plt.grid()
        plt.savefig("Media/Test/Vision/Vision_distance_Error_vs_iteration.png")  # Save the figure as a PNG file
        plt.show()

        plt.figure(figsize=(10, 6))
        average_vision_error = data["position_error"].abs().mean()
        max_vision_error = data["position_error"].abs().max()
        best_vision_error = data["actual_velocity"].abs().min()

        plt.bar(["Avrg Vision", "Max Vision"],
                [average_vision_error, max_vision_error],
                color=['blue', 'orange']
                )
        plt.title('Vision Position Error Statistics')
        plt.xlabel('Error Type')
        plt.ylabel('Position Error (m)')
        plt.savefig("Media/Test/Vision/Vision_Position_Error_Statistics.png")  # Save the figure as a PNG file
        plt.show()
        print(f"Average Vision Error: {average_vision_error}")
        print(f"Max Vision Error: {max_vision_error}")
        print(f"Best Vision Error: {best_vision_error}")
        print(f"number of successful tests: {succesful_tests}/{len(data)}")
        

        plt.figure(figsize=(10, 6))

        plt.bar(["Best Vision"],
                [best_vision_error],
                color=['green']
                )
        plt.title('best distance away of the camera from the target')
        plt.xlabel('best distance away of the camera from the target')
        plt.ylabel('Position Error (m)')
        plt.savefig("Media/Test/Vision/Best_Vision_Distance.png")  # Save the figure as a PNG file
        plt.show()

        print(f"time taken for the tests: {data['time'].iloc[-1]} seconds")

    if kind == 'kinematics' or kind == 'all':

        # Extract the 3D position and target position data from the DataFrame
        position_3d_data = data['additional_info']
        target_position_data = data['target_position']

        # Convert the stored 3D positions into separate X, Y, Z values
        position_3d = position_3d_data.apply(eval)
        target_position_3d = target_position_data.apply(eval)

        # Extract X, Y, Z positions for both actual and target positions
        x_position = position_3d.apply(lambda p: p[0])
        y_position = position_3d.apply(lambda p: p[1])
        z_position = position_3d.apply(lambda p: p[2])
        target_x_position = target_position_3d.apply(lambda p: p[0])
        target_y_position = target_position_3d.apply(lambda p: p[1])
        target_z_position = target_position_3d.apply(lambda p: p[2])

        # Create a 3D position error plot
        x_error = x_position - target_x_position
        y_error = y_position - target_y_position
        z_error = z_position - target_z_position

        # plot the 3D position error vs time
        plt.figure(figsize=(10, 6))
        plt.plot(data['time'], x_error, label='X Error')
        plt.plot(data['time'], y_error, label='Y Error')
        plt.plot(data['time'], z_error, label='Z Error')

        plt.title('3D Position Error vs Time')
        plt.xlabel('Time (s)')
        plt.ylabel('Error (m)')
        plt.legend()
        plt.grid()
        plt.savefig("Media/Test/Kinematics/3D_Position_Error_vs_Time.png")  # Save the figure as a PNG file
        plt.show()

        # plot the position error vs joint index
        plt.figure(figsize=(10, 6))
        plt.plot(data['joint'], data['desired_position'], label='Error')

        plt.title('Position Error vs iteration')
        plt.xlabel('Joint')
        plt.ylabel('Error (m)')
        plt.legend()
        plt.grid()
        plt.savefig("Media/Test/Kinematics/Position_Error_vs_Joint.png")  # Save the figure as a PNG file
        plt.show()

        # plot the orientation error vs iteration
        plt.figure(figsize=(10, 6))
        plt.plot(data['joint'], data['actual_position'], label='Orientation Error')
        plt.title('Orientation Error vs iteration')
        plt.xlabel('Iteration')
        plt.ylabel('Orientation Error (rad)')
        plt.legend()
        plt.grid()
        plt.savefig("Media/Test/Kinematics/Orientation_Error_vs_iteration.png")  # Save the figure as a PNG file
        plt.show()

        # plot the number of successful simulations vs iteration
        plt.figure(figsize=(10, 6))
        plt.plot(data['joint'], [succesful_tests for _ in range(len(data['joint']))], label='successful simulations')
        plt.title('successful simulations vs iteration')
        plt.xlabel('iteration')
        plt.ylabel('successful simulations')
        plt.legend()
        plt.grid()
        plt.savefig("Media/Test/Kinematics/Successful_Simulations_vs_iteration.png")  # Save the figure as a PNG file
        plt.show()

        # Calculate average and maximum errors for pose and orientation
        average_pose_error = data["desired_position"].abs().mean()
        max_pose_error = data["desired_position"].abs().max()
        average_orientation_error = data["actual_position"].abs().mean()
        max_orientation_error = data["actual_position"].abs().max()

        print(f"Average Pose Error: {average_pose_error}")
        print(f"Max Pose Error: {max_pose_error}")
        print(f"Average Orientation Error: {average_orientation_error}")
        print(f"Max Orientation Error: {max_orientation_error}")

        # Generate a bar plot for average and maximum errors for pose and orientation
        plt.figure(figsize=(10, 6))
        plt.bar(["Avrg Pose", "Max Pose", "Avrg orientation", "Max Orientation"],
                [average_pose_error, max_pose_error, average_orientation_error, max_orientation_error],
                color=['blue', 'orange', 'green', 'red']
                )

        plt.title('Error Statistics')
        plt.xlabel('Error Type')
        plt.ylabel('Error (m)')
        plt.legend()
        plt.grid()
        plt.savefig("Media/Test/Kinematics/Error_Statistics.png")  # Save the figure as a PNG file
        plt.show()

    if kind == 'trajectory' or kind == 'all':

        q_current = np.stack(data['desired_position'].apply(ast.literal_eval).to_numpy())
        q_goal = np.stack(data['actual_position'].apply(ast.literal_eval).to_numpy())

        test_number = np.arange(len(data))

        # Plot the desired and actual joint positions for each joint over the tests
        plt.figure(figsize=(12, 6))

        for joint in range(q_current.shape[1]):

            plt.plot(
                test_number,
                q_current[:, joint],
                label = f"Joint {joint + 1} Desired",
                color = plt.cm.tab10(joint)  # Use a colormap for different joints
            )
            plt.plot(
                test_number,
                q_goal[:, joint],
                linestyle = "--",
                label = f"Joint {joint + 1} Actual",
                color = plt.cm.tab10(joint)  # Use the same colormap for consistency
            )

        plt.title('Start and goal joint positions for each joint over the tests')
        plt.xlabel('test')
        plt.ylabel('Joint Position (rad)')
        plt.legend(ncol=2)
        plt.grid()
        plt.savefig("Media/Test/Trajectory/Trajectory_Test_Positions.png")
        plt.show()

        # Extract maximum velocities and accelerations for each joint from the log data
        max_velocities = data['actual_velocity'].apply(ast.literal_eval).apply(lambda x: np.max(np.abs(x)) if isinstance(x, list) and len(x) > 0 else 0)
        max_accelerations = data["additional_info"].apply(ast.literal_eval).apply(lambda x: np.max(np.abs(x)) if isinstance(x, list) and len(x) > 0 else 0)
        
        # Generate bar plots for maximum velocity and acceleration across all joints
        plt.figure(figsize=(12, 6))
        plt.bar(["Max velocity", "Max acceleration"],
                [np.max(max_velocities.max()), np.max(max_accelerations.max())],
                color=['blue', 'orange']
                )
        plt.title('Trajectory Maximum Statistics')
        plt.xlabel('Statistic Type')
        plt.ylabel('Value')
        plt.grid()
        plt.savefig("Media/Test/Trajectory/Trajectory_Max.png")
        plt.show()


        # Generate bar plots for each joint's maximum velocity and acceleration
        for i in range(7):

            plt.figure(figsize=(12, 6))
            plt.bar([f"Joint {i + 1} Max Velocity", f"Joint {i + 1} Max Acceleration"],
                    [np.max(max_velocities[ i]), np.max(max_accelerations[ i])],
                    color=['blue', 'orange']
                    )
            plt.title(f'Joint {i + 1} Maximum Statistics')
            plt.xlabel('Statistic Type')
            plt.ylabel('Value')
            plt.grid()
            plt.savefig(f"Media/Test/Trajectory/Joint_{i + 1}_Max.png")
            plt.show()

def plot_joint_data(log_file):
    """
    Plots the joint data from the log file.
    and generates plots for position, error, and joint data.
    Args:
        log_file (str): Path to the log file.
    """
    # Read the log file into a pandas DataFrame
    data = pd.read_csv(log_file)

    # Initialize lists to store average, final, and maximum errors for each joint
    average_errors = []
    final_errors = []
    max_errors = []

    # Extract the 3D position and target position data from the DataFrame
    position_3d_data = data['additional_info']
    target_position_data = data['target_position']

    # Convert the stored 3D positions into separate X, Y, Z values
    position_3d = position_3d_data.apply(eval)
    target_position_3d = target_position_data.apply(eval)

    # Extract X, Y, Z positions for both actual and target positions
    x_position = position_3d.apply(lambda p: p[0])
    y_position = position_3d.apply(lambda p: p[1])
    z_position = position_3d.apply(lambda p: p[2])
    target_x_position = target_position_3d.apply(lambda p: p[0])
    target_y_position = target_position_3d.apply(lambda p: p[1])
    target_z_position = target_position_3d.apply(lambda p: p[2])

    
    # Create a 3D position plot and a 3D position error plot
    plt.figure(figsize=(10, 6))
    plt.plot(data['time'], x_position, label='X Position')
    plt.plot(data['time'], y_position, label='Y Position')
    plt.plot(data['time'], z_position, label='Z Position')
    plt.plot(data['time'], target_x_position, label='Target X Position', linestyle='--', color='blue')
    plt.plot(data['time'], target_y_position, label='Target Y Position', linestyle='--', color='orange')
    plt.plot(data['time'], target_z_position, label='Target Z Position', linestyle='--', color='green')

    plt.title('3D Position vs Time')
    plt.xlabel('Time (s)')
    plt.ylabel('Position (m)')
    plt.legend()
    plt.grid()
    plt.savefig("Media/Sim/3D_Position_vs_Time.png")  # Save the figure as a PNG file
    plt.show()

    # Create a 3D position error plot
    x_error = x_position - target_x_position
    y_error = y_position - target_y_position
    z_error = z_position - target_z_position

    plt.figure(figsize=(10, 6))
    plt.plot(data['time'], x_error, label='X Error')
    plt.plot(data['time'], y_error, label='Y Error')
    plt.plot(data['time'], z_error, label='Z Error')

    plt.title('3D Position Error vs Time')
    plt.xlabel('Time (s)')
    plt.ylabel('Error (m)')
    plt.legend()
    plt.grid()
    plt.savefig("Media/Sim/3D_Position_Error_vs_Time.png")  # Save the figure as a PNG file
    plt.show()

    # Generate plots for each joint's desired vs actual position and calculate average, final, and maximum errors
    for i in range(7):

        joint_data = data[data['joint'] == i]

        plt.figure(figsize=(10, 6))
        plt.plot(joint_data['time'], joint_data['desired_position'], label='Desired Position', color='blue')
        plt.plot(joint_data['time'], joint_data['actual_position'], label='Actual Position', color='orange')
        plt.title(f'Joint {i} Position Over Time')
        plt.xlabel('Time (s)')
        plt.ylabel('Position (rad)')
        plt.legend()
        plt.grid()
        plt.savefig(f"Media/Sim/Joint_{i}_Position_Over_Time.png")  # Save the figure as a PNG file
        plt.show()

        average_error = joint_data["position_error"].abs().mean()
        average_errors.append(average_error)

        final_data = joint_data.tail(max(1, int(len(joint_data) * 0.1)))  # Last 10% of the data

        final_error = final_data["position_error"].abs().mean()
        final_errors.append(final_error)

        max_error = final_data["position_error"].abs().max()
        max_errors.append(max_error)

    # Convert the error lists to pandas Series for easier plotting
    average_errors = pd.Series(average_errors, index=range(1,8))
    final_errors = pd.Series(final_errors, index=range(1,8))
    max_errors = pd.Series(max_errors, index=range(1,8))

    # Generate bar plots for average, final, and maximum errors for each joint
    plt.figure(figsize=(10, 6))
    plt.bar(average_errors.index, average_errors.values, color='green')
    plt.title('Average Position Error for Each Joint')
    plt.xlabel('Joint')
    plt.ylabel('Average Position Error (rad)')
    plt.grid(axis='y')
    plt.savefig("Media/Sim/Average_Position_Error_for_Each_Joint.png")  # Save the figure as a PNG file
    plt.grid()
    plt.show()

    # Generate bar plots for final and maximum errors for each joint
    plt.figure(figsize=(10, 6))
    plt.bar(final_errors.index, final_errors.values, color='purple')
    plt.title('Final Average Position Error for Each Joint')
    plt.xlabel('Joint')
    plt.ylabel('Final Average Position Error (rad)')
    plt.xticks(range(1, 8))
    plt.grid(axis='y')
    plt.savefig("Media/Sim/Final_Average_Position_Error_for_Each_Joint.png")  # Save the figure as a PNG file
    plt.show()

    # Generate bar plots for maximum errors for each joint
    plt.figure(figsize=(10, 6))
    plt.bar(max_errors.index, max_errors.values, color='red')
    plt.title('Maximum Position Error for Each Joint')
    plt.xlabel('Joint')
    plt.ylabel('Maximum Position Error (rad)')
    plt.xticks(range(1, 8))
    plt.grid(axis='y')
    plt.savefig("Media/Sim/Maximum_Position_Error_for_Each_Joint.png")  # Save the figure as a PNG file
    plt.show()
