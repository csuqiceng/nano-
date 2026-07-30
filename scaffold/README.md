# robot-agent-platform scaffold

This scaffold provides a minimal FastAPI backend, a simple SafetyChecker, a MockAdapter and a tiny frontend to demonstrate the intended control flow described in the repository docs.

This is a development starting point — the implementation is intentionally small and synchronous in places for clarity. It is NOT production-ready and does not implement real MoveIt, ROS2, or hardware safety controllers.

Quickstart (local, without Docker):

1. python 3.10+ recommended
2. cd scaffold/backend
3. python -m venv .venv && source .venv/bin/activate
4. pip install -r requirements.txt
5. uvicorn app.main:app --reload --port 8000
6. open scaffold/frontend/index.html in a browser (or serve it) and submit a task to POST http://localhost:8000/execute_task

Quickstart (Docker):

1. cd scaffold/backend
2. docker build -t rap-scaffold .
3. docker run -p 8000:8000 rap-scaffold
4. open scaffold/frontend/index.html and submit (note: when running via file:// you may need to adjust fetch URL to include host and port)

Notes:
- The SafetyChecker enforces a small whitelist and a simple workspace box. Replace with MoveIt+planning+collision checks for real usage.
- The MockAdapter simulates task execution by updating an in-memory pose.
- The code is intended to be expanded into separate ROS2 packages, a real web frontend (React), and integrated with real hardware controllers and a hardware safety loop.

If you want, I can:
- add a Docker Compose to run backend + simple static file server for the frontend
- open a PR with this scaffold
- convert PRD MVP tasks into GitHub issues
