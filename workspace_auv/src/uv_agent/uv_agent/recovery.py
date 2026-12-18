"""Action-count based progress monitoring; telemetry polls never consume a retry."""
class ProgressWatch:
    def __init__(self):
        self.key = None
        self.best = None
        self.last_progress_step = 0
        self.last_step = None

    def reset(self):
        self.key = None
        self.best = None
        self.last_step = None

    def observe(self, key, step, score, window):
        if key != self.key:
            self.key, self.best = key, score
            self.last_progress_step, self.last_step = step, step
            return False
        if step == self.last_step:
            return False
        self.last_step = step
        if score > self.best + .03:
            self.best, self.last_progress_step = score, step
        return step-self.last_progress_step >= window
