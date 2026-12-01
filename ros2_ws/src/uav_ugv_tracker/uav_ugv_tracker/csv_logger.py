import csv
import math
from pathlib import Path


class DistanceLogger:

    def __init__(self, filename="uav_ugv_distance.csv"):
        self.filename = Path(filename)

        file_exists = (
            self.filename.exists() and self.filename.stat().st_size > 0
        )

        if not file_exists:
            with open(self.filename, "w", newline="") as file:
                writer = csv.writer(file)
                writer.writerow([
                    "timestamp",
                    "uav_x",
                    "uav_y",
                    "ugv_x",
                    "ugv_y",
                    "horizontal_distance"
                ])

    def log_distance(self, timestamp, uav_x, uav_y, ugv_x, ugv_y):

        distance = math.hypot(
            uav_x - ugv_x,
            uav_y - ugv_y
        )

        with open(self.filename, "a", newline="") as file:
            writer = csv.writer(file)

            writer.writerow([
                timestamp,
                uav_x,
                uav_y,
                ugv_x,
                ugv_y,
                distance
            ])

        return distance
