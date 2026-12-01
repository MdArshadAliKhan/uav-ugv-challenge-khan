class PoseValidator:

    def __init__(self, max_age=1.0):
        self.max_age = max_age

    def is_fresh(self, pose_timestamp, current_timestamp):
        age = current_timestamp - pose_timestamp
        return 0.0 <= age <= self.max_age
