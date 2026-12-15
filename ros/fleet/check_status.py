"""Check a saved /fleet/status message (used by CI). Fails loudly if the fleet isn't healthy.

ros2 topic echo --once --full-length /fleet/status std_msgs/msg/String > status.txt
python3 ros/fleet/check_status.py status.txt
"""

import json
import re
import sys

text = open(sys.argv[1]).read()
match = re.search(r"data: '(.*)'", text, re.S)
status = json.loads(match.group(1) if match else text)
activities = [robot["activity"] for robot in status["robots"]]
print(
    f"t={status['time_s']}s delivered={status['delivered']} collisions={status['collisions']} robots={activities}"
)

assert status["time_s"] > 100, "the simulation barely ran"
assert status["delivered"] > 0, "no orders were delivered"
assert status["collisions"] == 0, "robots collided"
assert activities[0] == "broken", "robot 0 should be broken after /fleet/breakdown"
print("Fleet smoke test passed")
