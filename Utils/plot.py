import ast
import pandas as pd

import matplotlib.pyplot as plt
import numpy as np
from Utils import logger
import constants

def plot_joint_data(log_file):
    """
    Plots simulation joint data, including 3D position, position error,
    individual joint positions, and joint error statistics.

    Args:
        log_file (str): Path to the log file.
    """
    data = pd.read_csv(log_file)

    time = data["time"]
    joint_numbers = range(7)

    position_3d = data["additional_info"].apply(ast.literal_eval)
    target_position_3d = data["target_position"].apply(ast.literal_eval)

    # Plot actual and target 3D position
    plot_3d_positions(
        title="3D Position vs Time",
        iterations=time,
        positions=position_3d,
        actual_positions=target_position_3d,
        folder="Sim"
    )

    # Calculate and plot 3D position error
    position_errors = np.stack([
        np.asarray(actual) - np.asarray(target)
        for actual, target in zip(position_3d, target_position_3d)
    ])

    for i, axis in enumerate(["X", "Y", "Z"]):
        plot(
            title=f"{axis} Position Error vs Time",
            x=time,
            y=position_errors[:, i],
            xlabel="Time (s)",
            ylabel="Error (m)",
            folder="Sim"
        )

    average_errors = []
    final_errors = []
    max_errors = []

    for joint_index in joint_numbers:
        joint_data = data[data["joint"] == joint_index]

        plot(
            title=f"Joint {joint_index + 1} Position Over Time",
            x=joint_data["time"],
            y=joint_data["actual_position"],
            xlabel="Time (s)",
            ylabel="Position (rad)",
            folder="Sim"
        )

        plot(
            title=f"Joint {joint_index + 1} Desired Position",
            x=joint_data["time"],
            y=joint_data["desired_position"],
            xlabel="Time (s)",
            ylabel="Position (rad)",
            folder="Sim"
        )

        # Calculate joint errors
        absolute_errors = joint_data["position_error"].abs()

        average_errors.append(absolute_errors.mean())

        final_data = absolute_errors.tail(max(1, int(len(absolute_errors) * 0.1)))

        final_errors.append(final_data.mean())
        max_errors.append(final_data.max())

    # Plot joint error statistics
    plot_statistics(
        title="Average Position Error for Each Joint",
        labels=[f"Joint {i + 1}" for i in joint_numbers],
        values=average_errors,
        folder="Sim"
    )

    plot_statistics(
        title="Final Average Position Error for Each Joint",
        labels=[f"Joint {i + 1}" for i in joint_numbers],
        values=final_errors,
        folder="Sim"
    )

    plot_statistics(
        title="Maximum Position Error for Each Joint",
        labels=[f"Joint {i + 1}" for i in joint_numbers],
        values=max_errors,
        folder="Sim"
    )

def test_logger(log_file, seed=constants.Constants.Simulation.SEED):
    """
    Plots the joint data from the log file.
    and generates plots for position, error, and joint data.
    Args:
        log_file (str): Path to the log file.
    """
    
    # read the log file into a pandas DataFrame
    data = pd.read_csv(log_file)
    log = logger.ResultsSaver()

    kind_of_test = constants.Constants.Simulation.KIND_OF_TEST

    if kind_of_test == "vision":
        
        elapsed_time = data["elapsed"]
        iterations = data["iterations"]
        target_position = data["target_position"].apply(eval)
        error = data["error"]
        distance = data["distance"]
        can_see_target = data["can_see"]
        actual_target_position = data["actual_target_position"].apply(eval)
        failed_tests = data["failed_tests"]
        successful_tests = data["successful_tests"]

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
            values=[len(data[data["error"] < 0.1]), len(data[data["error"] >= 0.1])],
            folder="Vision"
        )

        plot_statistics(
            title="Vision Test Statistics(error)",
            labels=["best_error", "worst_error", "average_error"],
            values=[error.min(), error.max(), error.mean()],
            folder="Vision"
        )

        log.save_results({
                "average_error": error.mean(),
                "min_error": error.min(),
                "max_error": error.max(),
                "seed": seed,
                "successful_tests": int(successful_tests.max()),
                "failed_tests": int(failed_tests.max()),
                "elapsed_time": float(elapsed_time.max())
            }, "Tests/Results/results.json")
        
    if kind_of_test == "kinematics":

        elapsed_time = data["elapsed"]
        test_number = data["test_number"]
        pose_error = data["pose_error"]
        orientation_error = data["orientation_error"]
        position_solution = data["position_solution"].apply(eval)
        target_position = data["target_position"].apply(eval)
        failed_count = data["failed_tests"]
        success_count = data["successful_tests"]
        max_iterations_reached = data["max_iterations_reached"]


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

        log.save_results({

                "average_pose_error": pose_error.mean(),
                "average_orientation_error": orientation_error.mean(),
                "min_pose_error": pose_error.min(),
                "max_pose_error": pose_error.max(),
                "min_orientation_error": orientation_error.min(),
                "max_orientation_error": orientation_error.max(),
                "seed": seed,
                "successful_tests": int(success_count.max()),
                "failed_tests": int(failed_count.max()),
                "max_iterations_reached": int(max_iterations_reached.max()),
                "elapsed_time": float(elapsed_time.max())
            }, "Tests/Results/results.json")

    if kind_of_test == "trajectory":

        elapsed_time = data["elapsed"]
        test_number = data["test_number"]
        q_current = np.stack(data['q_current'].apply(ast.literal_eval).to_numpy())
        q_goal = np.stack(data["q_goal"].apply(ast.literal_eval).to_numpy())
        time_passed = data["time_passed"]
        velocities = data["velocities"].apply(eval)
        accelerations = data["accelerations"].apply(eval)
        success_count = data["successful_tests"]
        failed_count = data["failed_tests"]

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

        log.save_results({
                "average_error": np.mean([np.mean([vel[i] for vel in velocities]) for i in range(7)]),
                "min_error": np.min([np.min([vel[i] for vel in velocities]) for i in range(7)]),
                "max_error": np.max([np.max([vel[i] for vel in velocities]) for i in range(7)]),
                "average_acceleration": np.mean([np.mean([acc[i] for acc in accelerations]) for i in range(7)]),
                "min_acceleration": np.min([np.min([acc[i] for acc in accelerations]) for i in range(7)]),
                "max_acceleration": np.max([np.max([acc[i] for acc in accelerations]) for i in range(7)]),
                "seed": seed,
                "successful_tests": int(success_count.max()),
                "failed_tests": int(failed_count.max()),
                "elapsed_time": float(elapsed_time.max())
            })

def plot(title, x, y, xlabel, ylabel,folder=None):
    plt.figure(figsize=(12, 8))
    plt.plot(x, y)
    plt.title(title)
    plt.xlabel(xlabel)
    plt.ylabel(ylabel)
    plt.legend()
    plt.grid()
    dir = f"Media/{folder}" if constants.Constants.Simulation.ENABLE_SIMULATION else f"Media/Test/{folder}"
    if folder:
        plt.savefig(f"{dir}/{title}.png".replace(" ", "_"))

    else:
        plt.savefig(f"Media/Test/{title}.png".replace(" ", "_"))
        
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
    dir = f"Media/{folder}" if constants.Constants.Simulation.ENABLE_SIMULATION else f"Media/Test/{folder}"

    if folder:
        plt.savefig(f"{dir}/{title}.png".replace(" ", "_"))
    
    else:
        plt.savefig(f"Media/Test/{title}.png".replace(" ", "_"))

    plt.show()

def plot_statistics(title, labels, values, folder=None):
    plt.figure(figsize=(12, 8))
    plt.bar(labels, values)
    plt.title(title)
    plt.xlabel("Metrics")
    plt.ylabel("Values")
    plt.grid()
    dir = f"Media/{folder}" if constants.Constants.Simulation.ENABLE_SIMULATION else f"Media/Test/{folder}"


    if folder:
        plt.savefig(f"{dir}/statistics/{title}.png".replace(" ", "_"))

    else:
        plt.savefig(f"Media/Test/{title}.png".replace(" ", "_"))
    
    plt.show()