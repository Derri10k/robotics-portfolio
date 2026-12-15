"""Fleet Management System: warehouse robots that take jobs, navigate, avoid conflicts and recover from failures."""


def cpp_available() -> bool:
    """True if the optional C++ planner core (fleet.fleet_core) has been built."""
    try:
        from fleet import fleet_core  # noqa: F401
    except ImportError:
        return False
    return True
