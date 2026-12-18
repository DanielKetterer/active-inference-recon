import pytest


def pytest_collection_modifyitems(config, items):
    """Scene tests (about an hour) run only when selected: -m scene."""
    expr = config.getoption("-m") or ""
    if "scene" in expr and "not scene" not in expr:
        return
    skip = pytest.mark.skip(reason="N4 scene protocol: run with -m scene")
    for item in items:
        if "scene" in item.keywords:
            item.add_marker(skip)
