from pydantic import BaseModel, Field
from typing import List, Tuple, Optional

ALLOWED_TASK_TYPES = {"pick_and_place", "move_to", "open_gripper", "close_gripper"}

class TaskParams(BaseModel):
    task_type: str
    target: Optional[dict]
    destination: Optional[dict]
    speed: float = Field(..., ge=0.0, le=1.0)
    safety_check_level: Optional[str] = "static_only"

class RobotState(BaseModel):
    estop_active: bool = False
    joint_angles: Optional[List[float]] = None
    cartesian_pose: Optional[List[float]] = None

class SafetyResult(BaseModel):
    approve: bool
    reason: Optional[str] = None
    trajectory: Optional[dict] = None


class SafetyChecker:
    """Simplified SafetyChecker based on the project design doc.
    This is a scaffold for development and testing only.
    """

    def __init__(self):
        # workspace bounds: x,y,z in meters
        self.workspace_min = (-1.0, -1.0, 0.0)
        self.workspace_max = (1.0, 1.0, 1.5)

    def _in_workspace(self, pos):
        if pos is None or len(pos) < 3:
            return False
        x, y, z = pos[0], pos[1], pos[2]
        return (
            self.workspace_min[0] <= x <= self.workspace_max[0]
            and self.workspace_min[1] <= y <= self.workspace_max[1]
            and self.workspace_min[2] <= z <= self.workspace_max[2]
        )

    def check(self, task_params: TaskParams, robot_state: RobotState) -> SafetyResult:
        # 0. hardware estop
        if robot_state.estop_active:
            return SafetyResult(approve=False, reason="硬件急停已触发")

        # 1. task_type whitelist
        if task_params.task_type not in ALLOWED_TASK_TYPES:
            return SafetyResult(approve=False, reason="非法 task_type")

        # 2. speed limit
        if not (0.0 <= task_params.speed <= 1.0):
            return SafetyResult(approve=False, reason="速度超限")

        # 3. workspace check (destination)
        dest = None
        if task_params.destination:
            dest = task_params.destination.get("position")
        elif task_params.target:
            # fallback to target position
            dest = task_params.target.get("position")

        if dest is not None and not self._in_workspace(dest):
            return SafetyResult(approve=False, reason="超出工作空间")

        # 4. (placeholder) trajectory planning success
        # In real system this would call MoveIt planning and collision checking
        trajectory = {"planned": True, "points": []}

        return SafetyResult(approve=True, trajectory=trajectory)
