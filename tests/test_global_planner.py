def test_dummy_global_planner_import():
    import sys, pathlib
    base = pathlib.Path(__file__).resolve().parents[1]
    sys.path.append((base / 'src').as_posix())
    import src.global_planner as gp
    assert hasattr(gp, 'astar_route')
