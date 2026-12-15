"""Pick-and-place over a wall, planned by MoveIt 2 and executed in Gazebo.

1. Puts a wall between the pick and place spots (in MoveIt's world AND in Gazebo).
2. Shows that our simple straight-line joint path from step 10 would hit the wall,
   by asking MoveIt to collision-check states along it.
3. For each step of the task: our numerical IK (step 9) picks the joint angles,
   MoveIt's OMPL planner finds a collision-free path there, and ros2_control
   executes it on the Gazebo arm.
4. Writes results/moveit_demo.md with planning times and path statistics.

Run it while moveit.launch.py is running:
    python3 ros/six_dof/moveit/obstacle_demo.py
"""

import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, PlanningScene, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))

from motion_control.numerical_ik import solve_ik  # noqa: E402
from motion_control.serial_arm import six_dof_arm  # noqa: E402
from motion_control.trajectory import QuinticTrajectory  # noqa: E402

JOINTS = [f"joint{i}" for i in range(1, 7)]
ERROR_NAMES = {
    -1: "planning failed",
    -2: "invalid motion plan",
    -3: "plan invalidated by environment change",
    -4: "controller failed during execution",
    -5: "timed out",
    -6: "preempted",
    -7: "invalid goal constraints",
    -10: "start state in collision",
    -12: "goal in collision",
    99999: "execution failed (the controller aborted the motion)",
}
HOME = np.array([0.0, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])

# The wall: centre (x, y, z) and size (x, y, z) in metres.
WALL_CENTRE = (-0.45, 0.13, 0.20)
WALL_SIZE = (0.40, 0.06, 0.40)
# MoveIt plans around a slightly bigger wall than the real one, so the arm keeps a safety
# gap even if it lags a little behind the plan (standard practice: "inflated" obstacles).
SAFETY_MARGIN = 0.05
ATTEMPTS = 3


def tool_down_pose(x, y, z):
    """A 4x4 pose with the tool at (x, y, z) pointing straight down."""
    T = np.eye(4)
    T[:3, :3] = [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]
    T[:3, 3] = [x, y, z]
    return T


TASK = [
    ("above pick", tool_down_pose(-0.50, -0.20, 0.30)),
    ("pick", tool_down_pose(-0.50, -0.20, 0.10)),
    ("lift", tool_down_pose(-0.50, -0.20, 0.30)),
    ("above place", tool_down_pose(-0.40, 0.45, 0.30)),
    ("place", tool_down_pose(-0.40, 0.45, 0.12)),
    ("retreat", tool_down_pose(-0.40, 0.45, 0.30)),
    ("home", None),
]


def spawn_wall_in_gazebo():
    """Add the same wall to the Gazebo world so you can see it."""
    sx, sy, sz = WALL_SIZE
    box = f"<box><size>{sx} {sy} {sz}</size></box>"
    sdf = (
        "<sdf version='1.9'><model name='wall'><static>true</static><link name='link'>"
        f"<collision name='c'><geometry>{box}</geometry></collision>"
        f"<visual name='v'><geometry>{box}</geometry>"
        "<material><diffuse>0.8 0.3 0.3 1</diffuse><ambient>0.8 0.3 0.3 1</ambient></material></visual>"
        "</link></model></sdf>"
    )
    x, y, z = WALL_CENTRE
    cmd = [
        "ros2",
        "run",
        "ros_gz_sim",
        "create",
        "-string",
        sdf,
        "-name",
        "wall",
        "-x",
        str(x),
        "-y",
        str(y),
        "-z",
        str(z),
    ]
    subprocess.run(cmd, check=False, capture_output=True, timeout=60)


class ObstacleDemo(Node):
    def __init__(self):
        super().__init__(
            "obstacle_demo", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)]
        )
        self.apply_scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.check_state = self.create_client(GetStateValidity, "/check_state_validity")
        self.move_group = ActionClient(self, MoveGroup, "/move_action")
        self.execute = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.current = None
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)

    def on_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if all(j in positions for j in JOINTS):
            self.current = np.array([positions[j] for j in JOINTS])

    def spin_for(self, seconds: float):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_ready(self):
        self.get_logger().info("Waiting for MoveIt...")
        for client in (self.apply_scene, self.check_state):
            if not client.wait_for_service(timeout_sec=90.0):
                raise RuntimeError("MoveIt is not running. Is moveit.launch.py running?")
        for action in (self.move_group, self.execute):
            if not action.wait_for_server(timeout_sec=90.0):
                raise RuntimeError("move_group action servers not available")
        while self.current is None:
            rclpy.spin_once(self, timeout_sec=0.1)

    def call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def add_wall(self):
        wall = CollisionObject()
        wall.header.frame_id = "world"
        wall.id = "wall"
        inflated = [d + 2 * SAFETY_MARGIN for d in WALL_SIZE]
        wall.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=inflated)]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = WALL_CENTRE
        pose.orientation.w = 1.0
        wall.primitive_poses = [pose]
        wall.operation = CollisionObject.ADD
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [wall]
        return self.call(self.apply_scene, ApplyPlanningScene.Request(scene=scene)).success

    def is_valid(self, q) -> bool:
        request = GetStateValidity.Request()
        request.group_name = "arm"
        request.robot_state = RobotState()
        request.robot_state.joint_state.name = JOINTS
        request.robot_state.joint_state.position = [float(v) for v in q]
        return self.call(self.check_state, request).valid

    def run_action(self, client, goal):
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError("MoveIt rejected the goal")
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return result_future.result().result

    def plan(self, q_goal):
        """Ask MoveIt for a collision-free path to the joint goal (planning only)."""
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = "arm"
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.5
        req.max_acceleration_scaling_factor = 0.5
        req.start_state.is_diff = True
        constraints = Constraints()
        for name, value in zip(JOINTS, q_goal):
            constraints.joint_constraints.append(
                JointConstraint(
                    joint_name=name,
                    position=float(value),
                    tolerance_above=1e-3,
                    tolerance_below=1e-3,
                    weight=1.0,
                )
            )
        req.goal_constraints = [constraints]
        goal.planning_options.plan_only = True
        return self.run_action(self.move_group, goal)

    def move(self, trajectory) -> int:
        """Send a planned path to ros2_control (through MoveIt) and wait until the arm finishes.

        Returns MoveIt's error code: 1 means success.
        """
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        return self.run_action(self.execute, goal).error_code.val


def path_length(points) -> float:
    q = np.array([p.positions for p in points])
    return float(np.linalg.norm(np.diff(q, axis=0), axis=1).sum()) if len(q) > 1 else 0.0


def main():
    arm = six_dof_arm()
    rclpy.init()
    node = ObstacleDemo()
    try:
        node.wait_ready()
        print("Adding the wall to MoveIt and Gazebo...")
        if not node.add_wall():
            raise RuntimeError("Could not add the wall to MoveIt's planning scene")
        spawn_wall_in_gazebo()

        # Joint targets from OUR IK, each warm-started from the previous one.
        targets, q = [], HOME
        for name, pose in TASK:
            if pose is None:
                q = HOME
            else:
                ik = solve_ik(arm, pose, initial_guess=q)
                if not ik.success:
                    raise RuntimeError(f"No IK solution for '{name}'")
                q = ik.q
            targets.append((name, q))

        # Would the simple straight-line joint path (lift -> above place) hit the wall?
        lift, above_place = targets[2][1], targets[3][1]
        direct = QuinticTrajectory(lift, above_place, 1.0)
        samples = [direct.sample(t).position for t in np.linspace(0, 1, 41)]
        collisions = sum(not node.is_valid(s) for s in samples)
        print(
            f"Direct joint-space path from 'lift' to 'above place': {collisions}/{len(samples)} states in collision"
        )

        rows = []
        for name, q_goal in targets:
            # Plan and execute; if execution fails, re-plan from wherever the arm actually is and try again.
            for attempt in range(1, ATTEMPTS + 1):
                start = time.monotonic()
                result = node.plan(q_goal)
                plan_time = time.monotonic() - start
                code = result.error_code.val
                if code == 1:
                    code = node.move(result.planned_trajectory)
                ok = code == 1
                if ok or attempt == ATTEMPTS:
                    break
                print(
                    f"  {name:12s} attempt {attempt} failed ({ERROR_NAMES.get(code, code)}), re-planning..."
                )
                node.spin_for(1.0)
            points = result.planned_trajectory.joint_trajectory.points
            duration = (
                points[-1].time_from_start.sec + points[-1].time_from_start.nanosec * 1e-9 if points else 0.0
            )
            rows.append((name, ok, plan_time, len(points), path_length(points), duration))
            status = (
                "OK"
                if ok
                else f"FAILED (MoveIt error code {code}: {ERROR_NAMES.get(code, 'see MoveItErrorCodes')})"
            )
            print(
                f"  {name:12s} {status:10s} planned in {plan_time:.3f} s, {len(points)} waypoints, {duration:.1f} s motion"
            )
            if not ok:
                break

        succeeded = sum(r[1] for r in rows)
        lines = [
            "# MoveIt 2 Obstacle Demo",
            "",
            f"A {WALL_SIZE[0]:.2f} x {WALL_SIZE[1]:.2f} x {WALL_SIZE[2]:.2f} m wall stands between the pick and place spots "
            f"(planned around with a {SAFETY_MARGIN * 100:.0f} cm safety margin).",
            "Joint targets come from our numerical IK; MoveIt (OMPL) plans collision-free paths and",
            "ros2_control executes them in Gazebo.",
            "",
            f"**Direct straight-line joint path (lift to above place):** {collisions} of {len(samples)} sampled states hit the wall.",
            "",
            f"**MoveIt:** {succeeded} of {len(TASK)} moves planned and executed.",
            "",
            "| move | result | planning time (s) | waypoints | joint path length (rad) | motion time (s) |",
            "|---|---|---|---|---|---|",
        ]
        for name, ok, plan_t, n, length, duration in rows:
            lines.append(
                f"| {name} | {'OK' if ok else 'FAILED'} | {plan_t:.3f} | {n} | {length:.2f} | {duration:.1f} |"
            )
        out = ROOT / "results"
        out.mkdir(exist_ok=True)
        (out / "moveit_demo.md").write_text("\n".join(lines) + "\n")
        print(f"\n{succeeded}/{len(TASK)} moves succeeded. Saved results/moveit_demo.md")
        if succeeded != len(TASK):
            sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
