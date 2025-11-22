def test_dummy_collision():
    import sys, pathlib
    base = pathlib.Path(__file__).resolve().parents[1]
    sys.path.append((base / 'src').as_posix())
    from src.collision import rects_intersect
    assert callable(rects_intersect)
