import pytest

from fleet.warehouse import Warehouse, default_warehouse


def test_default_warehouse_shape_and_stations():
    w = default_warehouse()
    assert (w.rows, w.cols) == (13, 24)
    assert len(w.chargers) == 3
    assert len(w.drop_offs) == 2
    for cell in w.chargers + w.drop_offs:
        assert w.is_free(cell)


def test_walls_and_shelves_are_blocked():
    w = default_warehouse()
    assert not w.is_free((0, 0))  # outer wall
    assert not w.is_free((3, 3))  # shelf
    assert not w.is_free((-1, 5))  # outside the map
    assert w.is_free((2, 5))


def test_neighbors_are_four_connected_and_free():
    w = default_warehouse()
    assert sorted(w.neighbors((2, 2))) == [(1, 2), (2, 1), (2, 3), (3, 2)]
    assert (2, 3) not in [n for n in w.neighbors((3, 2)) if n == (3, 3)]  # shelf excluded
    assert (3, 3) not in w.neighbors((2, 3))
    for n in w.neighbors((5, 10)):
        assert w.is_free(n)
        assert abs(n[0] - 5) + abs(n[1] - 10) == 1


def test_pick_points_touch_a_shelf():
    w = default_warehouse()
    shelves = set(w.shelf_cells())
    points = w.pick_points()
    assert len(points) > 20
    for r, c in points:
        assert {(r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)} & shelves


def test_bad_layouts_are_rejected():
    with pytest.raises(ValueError):
        Warehouse.from_layout("###\n#.\n###")
    with pytest.raises(ValueError):
        Warehouse.from_layout("###\n#X#\n###")
