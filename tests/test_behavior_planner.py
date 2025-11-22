def test_dummy_behavior_fsm():
    import sys, pathlib
    base = pathlib.Path(__file__).resolve().parents[1]
    sys.path.append((base / 'src').as_posix())
    from src.behavior_planner import FSM, State
    f = FSM()
    assert f.state == State.CRUISE
