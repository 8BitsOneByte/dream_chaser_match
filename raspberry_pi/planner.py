"""Reuse real fixed-camera maze recognition. No simulator or GUI imports."""
from .vision.fixed_maze import FixedScene


class Planner:
    def __init__(self):
        self.scene = FixedScene()

    def update(self, frame):
        result = self.scene.update(frame)
        # Export metadata only; full paths remain owned by the scene for later control.
        return {k: result.get(k) for k in ('status', 'visible_count', 'selected', 'error')}
