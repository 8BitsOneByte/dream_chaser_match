"""Reuse real fixed-camera maze recognition. No simulator or GUI imports."""
from .vision.fixed_maze import FixedScene


class Planner:
    def __init__(self):
        self.scene = FixedScene()
        self.latest = None

    def update(self, frame):
        result = self.scene.update(frame)
        self.latest = result
        # Export metadata only; full paths remain owned by the scene for later control.
        return {k: result.get(k) for k in ('status', 'visible_count', 'selected', 'error')}

    def selected_board(self, difficulty='all'):
        if not self.latest:return None
        boards=[b for b in self.latest.get('boards',[]) if b.get('valid') and b.get('confidence',0)>=.70]
        levels=('easy','medium','hard') if difficulty=='all' else (difficulty,)
        for level in levels:
            board=next((b for b in boards if b.get('difficulty')==level),None)
            if board is not None:return board
        return None
