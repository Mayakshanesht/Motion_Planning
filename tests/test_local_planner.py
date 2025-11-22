def test_dummy_local_planner():
    import sys, pathlib
    base = pathlib.Path(__file__).resolve().parents[1]
    sys.path.append((base / 'src').as_posix())
    from src.local_planner import quintic_coeffs
    import numpy as np
    c = quintic_coeffs(0,0,0,1,0,0,1)
    assert c.shape == (6,)
