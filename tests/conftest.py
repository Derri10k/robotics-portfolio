"""Shared pytest settings.

Hypothesis (property-based testing) profiles. Choose one with the HYPOTHESIS_PROFILE
environment variable; dev is the default.

    dev       50 examples per property. Quick, for running the tests on your own machine.
    ci        300 examples per property. Used by GitHub Actions.
    thorough  2,000 fresh random examples per property, for bug hunting:
              HYPOTHESIS_PROFILE=thorough python -m pytest tests/test_properties.py

dev and ci are derandomized: they try the same examples on every run, so a build can't go
red by chance. thorough is random every time, so each run explores new inputs.
"""

import os

from hypothesis import HealthCheck, settings

settings.register_profile("dev", max_examples=50, deadline=None, derandomize=True)
settings.register_profile(
    "ci", max_examples=300, deadline=None, derandomize=True, suppress_health_check=[HealthCheck.too_slow]
)
settings.register_profile(
    "thorough",
    max_examples=2000,
    deadline=None,
    print_blob=True,
    suppress_health_check=[HealthCheck.too_slow],
)
settings.load_profile(os.environ.get("HYPOTHESIS_PROFILE", "dev"))
