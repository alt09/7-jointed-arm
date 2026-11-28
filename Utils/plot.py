import ast
import pandas as pd

import matplotlib.pyplot as plt
import numpy as np

import constants

def test_logger(log_file):
    """
    Plots the joint data from the log file.
    and generates plots for position, error, and joint data.
    Args:
        log_file (str): Path to the log file.
    """
    # read the log file into a pandas DataFrame
    data = pd.read_csv(log_file)

    kind_of_test = constants.Constants.Simulation.KIND_OF_TEST

    if kind_of_test == "vision":
        
        elapsed_time = data["elapsed"]
        iterations = data["iterations"]
        target_position = data["target_position"].apply(eval)
        error = data["error"]
        distance = data["distance"]
        can_see_target = data["can_see"]
        actual_target_position = data["actual_target_position"].apply(eval)

        plot(
            title="Elapsed Time vs Iterations",
            x=iterations,
            y=elapsed_time,
            xlabel="Iterations",
            ylabel="Elapsed Time (s)",
            folder="Vision"
        )

        plot(
            title="Error vs Iterations",
            x=iterations,
            y=error,
            xlabel="Iterations",
            ylabel="Error (m)",
            folder="Vision"
        )

        plot(
            title="Can See Target vs Iterations",
            x=iterations,
            y=can_see_target,
            xlabel="Iterations",
            ylabel="Can See Target (bool)",
            folder="Vision"
        )

        plot_3d_positions(
            title="Vision Position vs Iteration",
            iterations=iterations,
            positions=target_position,
            actual_positions=actual_target_position,
            folder="Vision"
        )

        plot(
            title="Error vs Distance",
            x=distance,
            y=error,
            xlabel="Distance (m)",
            ylabel="Error (m)",
            folder="Vision"
        )
        plot_statistics(
            title="Vision Test Statistics(tests)",
            labels=["Successful Tests", "Failed Tests"],
            values=[len(data[data["can_see"] == True]), len(data[data["can_see"] == False])],
            folder="Vision"
        )

        plot_statistics(
            title="Vision Test Statistics(error)",
            labels=["best_error", "worst_error", "average_error"],
            values=[error.min(), error.max(), error.mean()],
            folder="Vision"
        )
    if kind_of_test == "kinematics":

        elapsed_time = data["elapsed"]
        test_number = data["test_number"]
        pose_error = data["pose_error"]
        orientation_error = data["orientation_error"]
        position_solution = data["position_solution"].apply(eval)
        target_position = data["target_position"].apply(eval)

        plot(
            title="Elapsed Time vs Test Number",
            x=test_number,
            y=elapsed_time,
            xlabel="Test Number",
            ylabel="Elapsed Time (s)",
            folder="Kinematics"
        )

        plot(
            title="Pose Error vs Test Number",
            x=test_number,
            y=pose_error,
            xlabel="Test Number",
            ylabel="Pose Error (m)",
            folder="Kinematics"
        )

        plot(
            title="Orientation Error vs Test Number",
            x=test_number,
            y=orientation_error,
            xlabel="Test Number",
            ylabel="Orientation Error (rad)",
            folder="Kinematics"
        )

        plot_3d_positions(
            title="Position Solution vs Test Number",
            iterations=test_number,
            positions=position_solution,
            actual_positions=target_position,
            folder="Kinematics"
        )

        plot_statistics(
            title="Kinematics Test Statistics(Pose Error)",
            labels=["best_pose_error", "worst_pose_error", "average_pose_error"],
            values=[pose_error.min(), pose_error.max(), pose_error.mean()],
            folder="Kinematics"
        )
        plot_statistics(
            title="Kinematics Test Statistics(Orientation Error)",
            labels=["best_orientation_error", "worst_orientation_error", "average_orientation_error"],
            values=[orientation_error.min(), orientation_error.max(), orientation_error.mean()],
            folder="Kinematics"
        )


    if kind_of_test == "trajectory":

        elapsed_time = data["elapsed"]
        test_number = data["test_number"]
        q_current = np.stack(data['q_current'].apply(ast.literal_eval).to_numpy())
        q_goal = np.stack(data["q_goal"].apply(ast.literal_eval).to_numpy())
        time_passed = data["time_passed"]
        velocities = data["velocities"].apply(eval)
        accelerations = data["accelerations"].apply(eval)

        plot(
            title="Elapsed Time vs Test Number",
            x=test_number,
            y=elapsed_time,
            xlabel="Test Number",
            ylabel="Elapsed Time (s)",
            folder="Trajectory"
        )

        for joint_index in range(7):  # Assuming 7 joints
            plot(
                title=f"Joint {joint_index + 1} Current Position vs Test Number",
                x=test_number,
                y=q_current[:, joint_index],
                xlabel="Test Number",
                ylabel=f"Joint {joint_index + 1} Current Position (rad)",
                folder="Trajectory/q_current"
            )

            plot(
                title=f"Joint {joint_index + 1} Goal Position vs Test Number",
                x=test_number,
                y=q_goal[:, joint_index],
                xlabel="Test Number",
                ylabel=f"Joint {joint_index + 1} Goal Position (rad)",
                folder="Trajectory/q_goal"
            )
        
        plot_statistics(
            title="Trajectory Test Statistics (Time Passed)",
            labels=["min(Time Passed)", "max(Time Passed)"],
            values=[float((time_passed[time_passed.idxmin()]).strip(']').split(',')[-1]),
                    float((time_passed[time_passed.idxmax()]).strip(']').split(',')[-1])],
            folder="Trajectory"
        )

        plot_statistics(
            title="Trajectory Test mean(Velocities)",
            labels=[f"Joint {i + 1}" for i in range(7)],
            values=[np.mean([vel[i] for vel in velocities]) for i in range(7)],
            folder="Trajectory"
        )

        plot_statistics(
            title="Trajectory Test mean(Accelerations)",
            labels=[f"Joint {i + 1}" for i in range(7)],
            values=[np.mean([acc[i] for acc in accelerations]) for i in range(7)],
            folder="Trajectory"
        )

def plot(title, x, y, xlabel, ylabel,folder=None):
    plt.figure(figsize=(12, 8))
    plt.plot(x, y)
    plt.title(title)
    plt.xlabel(xlabel)
    plt.ylabel(ylabel)
    plt.legend()
    plt.grid()

    if folder:
        plt.savefig(f"Media/Test/{folder}/{title}.png")

    else:
        plt.savefig(f"Media/Test/{title}.png")
        
    plt.show()

def plot_3d_positions(title,iterations, positions, actual_positions,folder=None):

    plt.figure(figsize=(10, 6))

    for i, axis in enumerate(["X", "Y", "Z"]):
        plt.plot(
            iterations,
            positions.apply(lambda p: p[i]),
            label=f"Measured {axis} Position",
            color=f"C{i}"
        )

        plt.plot(
            iterations,
            actual_positions.apply(lambda p: p[i]),
            linestyle="--",
            label=f"True {axis} Position",
            color=f"C{i}",
        )

    plt.title(title)
    plt.xlabel("Iterations")
    plt.ylabel("Position (m)")
    plt.legend()
    plt.grid()

    if folder:
        plt.savefig(f"Media/Test/{folder}/{title}.png")
    
    else:
        plt.savefig(f"Media/Test/{title}.png")

    plt.show()

def plot_statistics(title, labels, values, folder=None):
    plt.figure(figsize=(12, 8))
    plt.bar(labels, values)
    plt.title(title)
    plt.xlabel("Metrics")
    plt.ylabel("Values")
    plt.grid()

    if folder:
        plt.savefig(f"Media/Test/{folder}/statistics/{title}.png")

    else:
        plt.savefig(f"Media/Test/{title}.png")
    
    plt.show()