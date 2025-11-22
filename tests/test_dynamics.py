def test_dummy_dynamics_import():
    import sys, pathlib
    base = pathlib.Path(__file__).resolve().parents[1]
    sys.path.append((base / 'src').as_posix())
    from src.dynamic_bicycle_model import update_dynamics
    assert callable(update_dynamics)
