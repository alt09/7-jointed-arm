import ast
import csv
import os
import time
import pandas as pd
from datetime import datetime

import matplotlib.pyplot as plt
import numpy as np

from constants import Constants

class RobotLogger:

    def __init__(self, log_dir="logs"):
        """
        Initializes the RobotLogger.
        Args:
            log_dir (str): Directory where the log files will be saved.
        """
        os.makedirs(log_dir, exist_ok=True)

        timestamp = datetime.now().strftime(
            "%Y-%m-%d_%H-%M-%S"
        )


        if Constants.Simulation.ENABLE_SIMULATION:

            self.file = open(
                os.path.join(
                    log_dir, f"canadarm3_{timestamp}.csv"
                ),
                "w",
                newline=""
            )

            self.writer = csv.writer(self.file)

            self.writer.writerow(
                Constants.logger.REAL_SIM_COLUMS
            )

        else:

            self.file = open(
                os.path.join(
                    log_dir, f"{Constants.Simulation.KIND_OF_TEST}_test.csv"
                ),
                "w",
                newline=""
            )

            self.writer = csv.writer(self.file)


            columns = { 
                'kinematics': Constants.logger.KINEMATICS_TEST_COLUMS,
                'vision': Constants.logger.VISION_TEST_COLUMS,
                'trajectory': Constants.logger.TRAJECTORY_TEST_COLUMS
            }

            self.writer.writerow(
                columns.get(Constants.Simulation.KIND_OF_TEST, Constants.logger.REAL_SIM_COLUMS)
            )

        self.start_time = time.perf_counter()

    def log_joint(
        self,
        joint,
        desired_position,
        actual_position,
        actual_velocity,
        additional_info=None,
        target_position=None,
        end_time=None
    ):
        """
        Logs the joint data to the CSV file.
        Args:
            joint (int): Joint index.
            desired_position (float): Desired joint position.
            actual_position (float): Actual joint position.
            actual_velocity (float): Actual joint velocity.
            additional_info (any, optional): Additional information to log.
            target_position (list, optional): Target position of the end effector.
            end_time (float, optional): If specified, logging will stop after this time (in seconds).
        """
        elapsed = time.perf_counter() - self.start_time

        error = desired_position - actual_position

        # Log the joint data to the CSV file
        self.writer.writerow([
            elapsed,
            joint,
            desired_position,
            actual_position,
            error,
            actual_velocity,
            additional_info,
            target_position
        ])
        
        # If an end_time is specified and the elapsed time exceeds it, stop logging and close the file
        if end_time is not None and elapsed > end_time:

            print(f"Logging stopped after {end_time} seconds.")
            self.close()

    def log_tests(  
        self,
        any1=None,
        any2=None,
        any3=None,
        any4=None,
        any5=None,
        any6=None,
        end_time=None
    ):
        """
        Logs the test data to the CSV file.
        Args:
            any (int): An integer value.
            any (float): A float value.
            any (float): Another float value.
            any (float): Yet another float value.
            any (any, optional): Additional information to log.
            list (list, optional): A list of values.
            end_time (float, optional): If specified, logging will stop after this time (in seconds).
        """

        elapsed = time.perf_counter() - self.start_time
                
        self.writer.writerow([
        elapsed,
        any1,
        any2,
        any3,
        any4,
        any5,
        any6
        ])
                

        # If an end_time is specified and the elapsed time exceeds it, stop logging and close the file
        if end_time is not None and elapsed > end_time:

            print(f"Logging stopped after {end_time} seconds.")
            self.close()

    def close(self):
        """
        Closes the CSV file.
        """
        self.file.close()