"""Tests for GLB asset path configuration (SIM_ASSETS_DIR override)."""
import importlib
import os

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")


def _reload_with(monkeypatch, value):
    if value is None:
        monkeypatch.delenv("SIM_ASSETS_DIR", raising=False)
    else:
        monkeypatch.setenv("SIM_ASSETS_DIR", value)
    import main2_collision_free as sim
    return importlib.reload(sim)


def test_env_override_changes_all_paths(monkeypatch, tmp_path):
    sim = _reload_with(monkeypatch, str(tmp_path))
    assert sim.ASSETS_DIR == str(tmp_path)
    assert set(sim.GLB_PATHS) == {'car', 'animal', 'pedestrian', 'pothole_1',
                                  'pothole_2', 'manhole', 'tree', 'road'}
    for p in sim.GLB_PATHS.values():
        assert os.path.dirname(p) == str(tmp_path)
        assert p.endswith(".glb")
    assert sim.GLB_PATHS['animal'].endswith("cow.glb")


def test_default_keeps_original_location(monkeypatch):
    sim = _reload_with(monkeypatch, None)
    assert sim.ASSETS_DIR == r"D:\sih\assets"
