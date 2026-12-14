# Robotics Software Portfolio

Three connected projects, built in simulation:

1. **Motion-Control Laboratory** (`src/motion_control`): kinematics, trajectory planning, PID control and tracking-error analysis for a virtual robot arm.
2. **Fleet Management System** (coming next): warehouse robots that receive jobs, navigate, avoid conflicts and recover from failures.
3. **Verification Platform** (coming later): automated scenario testing, fault injection and CI reports for the other two.

## Quick start

```bash
python3 -m venv .venv --system-site-packages
source .venv/bin/activate
pip install -e ".[dev]"
python -m pytest
python scripts/plot_arm.py
```
