from fastapi import FastAPI, HTTPException
from pydantic import BaseModel
from typing import Optional
import asyncio

from app.safety import SafetyChecker, TaskParams as TaskParamsModel, RobotState as RobotStateModel, SafetyResult
from app.adapters import MockAdapter

app = FastAPI(title="robot-agent-platform-scaffold")

safety_checker = SafetyChecker()
adapter = MockAdapter()

class ExecuteRequest(BaseModel):
    task_params: TaskParamsModel
    robot_state: RobotStateModel

@app.on_event("startup")
async def startup_event():
    await adapter.connect()

@app.get("/health")
async def health():
    return {"status": "ok"}

@app.post("/execute_task")
async def execute_task(req: ExecuteRequest):
    # 1. run safety checks
    result = safety_checker.check(req.task_params, req.robot_state)
    if not result.approve:
        return {"approved": False, "reason": result.reason}

    # 2. simulate execution with MockAdapter
    ok = await adapter.execute_task(req.task_params.dict(), result.trajectory or {})
    return {"approved": True, "executed": ok, "trajectory": result.trajectory}

@app.post("/soft_stop")
async def soft_stop():
    ok = await adapter.soft_stop()
    return {"soft_stop": ok}
