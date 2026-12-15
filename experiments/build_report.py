"""Build docs/LAB_REPORT.md: one lab report that pulls together every experiment's results.

It reads the result files in results/ (written by the experiment and ROS scripts),
so the numbers in the report are always your latest real measurements.

    python experiments/build_report.py
"""

import re
from datetime import date
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"
OUT = ROOT / "docs" / "LAB_REPORT.md"


def body(name: str) -> str:
    """A results file without its title, with image links fixed to work from docs/."""
    path = RESULTS / name
    if not path.exists():
        return f"_Not run yet: `results/{name}` is missing._\n"
    lines = path.read_text().splitlines()
    if lines and lines[0].startswith("# "):
        lines = lines[1:]
    text = "\n".join(lines).strip() + "\n"
    text = re.sub(r"\]\((?!http)([^)]+\.(?:png|csv|md))\)", r"](../results/\1)", text)
    return text.replace("## ", "#### ")


def find(name: str, pattern: str, default: str = "n/a") -> str:
    path = RESULTS / name
    if not path.exists():
        return default
    match = re.search(pattern, path.read_text())
    return match.group(1) if match else default


def table_rows(name: str) -> list[list[str]]:
    path = RESULTS / name
    if not path.exists():
        return []
    rows = [
        line.strip("|").split("|") for line in path.read_text().splitlines() if line.startswith("| joint")
    ]
    return (
        [[c.strip() for c in r] for r in rows[1:]]
        if rows and rows[0][0].strip() == "joint"
        else [[c.strip() for c in r] for r in rows]
    )


def max_col(name: str, col: int) -> str:
    values = []
    for row in table_rows(name):
        try:
            values.append(float(row[col]))
        except (ValueError, IndexError):
            pass
    return f"{max(values):.2f}" if values else "n/a"


def headline() -> list[str]:
    ik_rate = find("ik_benchmark.md", r"warm start \| ([\d.]+ %)")
    ik_time = find("ik_benchmark.md", r"warm start \| [\d.]+ % \| ([\d.]+ ms)")
    gains = find("tuning_report.md", r"\*\*Best gains:\*\* (.+)")
    rise = find("tuning_report.md", r"rise time \| ([\d.]+ s)")
    overshoot = find("tuning_report.md", r"overshoot \| ([\d.]+ %)")
    position_err = max_col("gazebo_tracking.md", 1)
    torque_err = max_col("gazebo_tracking_pid_controller.md", 1)
    torque_peak = max_col("gazebo_tracking_pid_controller.md", 3)
    moveit_ok = find("moveit_demo.md", r"\*\*MoveIt:\*\* (\d+ of \d+)")
    naive = find("moveit_demo.md", r"path \(lift to above place\):\*\* (\d+ of \d+)")
    faults = find("fault_injection.md", r"\*\*(\d+ of \d+) scenarios passed")
    return [
        f"- **Numerical IK (6-DOF):** {ik_rate} success, {ik_time} median solve time (warm start).",
        f"- **PID tuning:** best gains {gains}, rise time {rise}, overshoot {overshoot}.",
        f"- **Gazebo tracking, standard position controller:** worst joint error {position_err} deg.",
        f"- **Gazebo tracking, our C++ torque controller:** worst joint error {torque_err} deg, "
        f"peak torque {torque_peak} N·m.",
        f"- **MoveIt 2 around a wall:** {moveit_ok} moves planned and executed; "
        f"the naive path had {naive} states in collision.",
        f"- **Fault injection:** {faults} scenarios passed.",
    ]


ARCHITECTURE = """```mermaid
flowchart LR
    subgraph Python["motion_control (pure Python, unit-tested)"]
        K[Kinematics<br/>FK, IK, Jacobian] --> T[Trajectory planner<br/>quintic]
        S[Safety rules<br/>validation + monitor]
    end
    P[Task script<br/>pick-and-place] --> K
    P --> M[MoveIt 2<br/>OMPL planning]
    T --> SUP[Safety supervisor<br/>ROS 2 node]
    S --> SUP
    SUP --> C[C++ PID torque controller<br/>ros2_control plugin, 1 kHz]
    M --> J[joint_trajectory_controller]
    C --> G[(Gazebo physics)]
    J --> G
    G -->|joint states| C
    G -->|joint states| SUP
```"""


def main():
    sections = [
        "# Robot Motion-Control Laboratory: Lab Report",
        "",
        f"_Generated {date.today().isoformat()} by `experiments/build_report.py` from the files in `results/`._",
        "",
        "## Summary",
        "",
        "A robot-arm motion-control stack built from first principles and then integrated with the standard "
        "ROS 2 tools: kinematics, trajectory planning, PID control, a custom C++ ros2_control controller, "
        "MoveIt 2 planning, Gazebo physics, and a safety layer verified by fault injection. "
        "Every result below is reproducible from this repository, and most of it is re-run automatically in CI.",
        "",
        "**Key results**",
        "",
        *headline(),
        "",
        "## 1. System architecture",
        "",
        ARCHITECTURE,
        "",
        "The core maths lives in a plain Python package with no ROS dependency, so it can be unit-tested in "
        "milliseconds. ROS 2 nodes wrap it. The URDF is generated from the same DH table the maths uses, and "
        "a test proves that the two agree.",
        "",
        "## 2. Methods",
        "",
        "- **Kinematics:** forward kinematics from Denavit-Hartenberg parameters. Inverse kinematics is closed-form "
        "for the 2-link arm and damped least squares (Levenberg-Marquardt) for the 6-DOF arm, with random restarts.",
        "- **Trajectories:** quintic polynomials, so velocity and acceleration are zero at both ends, with no jerk spikes. "
        "Our C++ controller uses cubic Hermite interpolation between waypoints.",
        "- **Control:** PID with anti-windup, integral clamping and output limits, implemented in both Python "
        "(analysis) and C++ (real-time ros2_control plugin at 1 kHz, commanding joint torques).",
        "- **Simulation:** a 2-link motor model (inertia, friction, gravity-like load) for fast experiments, and "
        "Gazebo Harmonic with a 6-DOF arm of realistic link masses for integration tests.",
        "- **Planning:** MoveIt 2 with OMPL, configured by hand (SRDF, kinematics, limits, controller mapping).",
        "- **Safety:** pre-motion validation (limits, speed, acceleration, jumps, NaN, tool height) and runtime "
        "monitoring (over-speed, tracking error, NaN, watchdog), with a latched, controlled safe stop.",
        "",
        "## 3. Results",
        "",
        "### 3.1 PID tuning (2-link arm, step response)",
        "",
        body("tuning_report.md"),
        "### 3.2 Robustness to sensor noise and payload",
        "",
        body("robustness.md"),
        "### 3.3 Numerical inverse kinematics (6-DOF)",
        "",
        body("ik_benchmark.md"),
        "### 3.4 Gazebo: standard position controller",
        "",
        body("gazebo_tracking.md"),
        "### 3.5 Gazebo: our C++ PID torque controller",
        "",
        body("gazebo_tracking_pid_controller.md"),
        "### 3.6 MoveIt 2 obstacle avoidance",
        "",
        body("moveit_demo.md"),
        "### 3.7 Safety fault injection",
        "",
        body("fault_injection.md"),
        "## 4. Discussion",
        "",
        "- **Integral action matters under load.** PD control leaves a steady error that grows in proportion to the "
        "load, while PID removes it (section 3.2). Sensor noise degrades both, but only gradually.",
        "- **Position control versus torque control.** The standard controller lets Gazebo move each joint directly, "
        "so its errors are small but it chatters slightly. Our torque controller has to hold the arm up against "
        "gravity itself, which is closer to real hardware, and it tracks smoothly. Its largest errors are on the "
        "light wrist joints, where joint friction is large compared with the gains.",
        "- **Warm-started IK** is roughly 5x faster than a cold start and almost always succeeds, which is why "
        "real controllers seed IK with the previous solution.",
        "- **Safety in layers:** most bad commands are stopped before any motion. Collisions are caught by the "
        "tracking-error and over-speed monitors within about 1.5 s of the move starting.",
        "",
        "## 5. Limitations and next steps",
        "",
        "- The controllers have no gravity compensation or dynamics feed-forward. Adding them would reduce the "
        "integral term's workload and the shoulder error.",
        "- The collision response depends on the tracking-error threshold (5 deg). A torque-based contact detector "
        "would react faster.",
        "- Everything is simulated. Real hardware would add backlash, encoder quantisation and communication delays.",
        "- Next: the Fleet Management System will reuse this motion stack for several robots.",
        "",
        "## 6. Reproducing these results",
        "",
        "```bash",
        "python -m pytest                                  # unit tests",
        "python experiments/tuning_sweep.py                 # 3.1",
        "python experiments/robustness.py                   # 3.2",
        "python experiments/ik_benchmark.py                 # 3.3",
        "ros2 launch ros/six_dof/gazebo.launch.py           # 3.4, then: python3 ros/six_dof/send_trajectory.py",
        "ros2 launch ros/six_dof/gazebo.launch.py controller:=pid   # 3.5, then: ... --controller pid",
        "ros2 launch ros/six_dof/moveit/moveit.launch.py    # 3.6, then: python3 ros/six_dof/moveit/obstacle_demo.py",
        "ros2 launch ros/six_dof/safety/safety.launch.py    # 3.7, then: python3 ros/six_dof/safety/fault_injection.py",
        "python experiments/build_report.py                 # this report",
        "```",
    ]
    OUT.parent.mkdir(exist_ok=True)
    OUT.write_text("\n".join(sections) + "\n")
    print(f"Wrote {OUT.relative_to(ROOT)}")
    for line in headline():
        print(line)


if __name__ == "__main__":
    main()
