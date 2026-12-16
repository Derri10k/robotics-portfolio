"""Verification Platform: scenario-based testing for the motion-control lab and the robot fleet.

A scenario is a small YAML file: which system to run, how to set it up, which
faults to inject, and the requirements the run must meet. The runner executes
scenarios, checks every requirement and writes a report.

    python -m verify run scenarios/
"""
