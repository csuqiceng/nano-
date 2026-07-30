from typing import Tuple, List, Dict, Any
from dataclasses import dataclass
import asyncio

@dataclass
class RobotState:
    joint_angles: Tuple[float, ...] = ()
    joint_torques: Tuple[float, ...] = ()
    cartesian_pose: Tuple[float, ...] = ()
    temperature: float = 0.0
    errors: list = None
    estop_active: bool = False


class MockAdapter:
    """A minimal in-memory adapter that simulates a robot for development and CI."""

    def __init__(self):
        self.connected = False
        self.state = RobotState()

    async def connect(self, config: Dict[str, Any] = None) -> bool:
        self.connected = True
        # set a default pose
        self.state.cartesian_pose = (0.3, 0.0, 0.5, 0, 0, 0)
        return True

    async def execute_task(self, task_params: Dict[str, Any], trajectory: Dict[str, Any]) -> bool:
        # simulate execution delay
        await asyncio.sleep(0.5)
        # naive simulation: update cartesian_pose if destination provided
        dest = task_params.get("destination") or task_params.get("target")
        if dest and isinstance(dest, dict):
            pos = dest.get("position")
            if pos and len(pos) >= 3:
                self.state.cartesian_pose = (pos[0], pos[1], pos[2], 0, 0, 0)
        return True

    async def get_safety_state(self) -> RobotState:
        return self.state

    async def get_display_state(self) -> Dict[str, Any]:
        return {
            "cartesian_pose": self.state.cartesian_pose,
            "temperature": self.state.temperature,
            "errors": self.state.errors,
            "estop_active": self.state.estop_active,
        }

    async def soft_stop(self) -> bool:
        # simulate soft stop
        await asyncio.sleep(0.05)
        return True

    async def disconnect(self) -> bool:
        self.connected = False
        return True
