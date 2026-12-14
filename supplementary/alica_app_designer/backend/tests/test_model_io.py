"""
Tests for the model I/O module.
"""

import json
import tempfile
from pathlib import Path

from src.model import read_model, write_model, list_model_files, generate_id


def test_read_write_roundtrip():
    """Test that read/write preserves model data."""
    plan = {
        "id": 1234567890123456789,
        "name": "TestPlan",
        "masterPlan": False,
        "states": [],
        "transitions": [],
        "entryPoints": [],
        "blackboard": [],
    }

    with tempfile.NamedTemporaryFile(suffix=".pml", delete=False, mode="w") as f:
        json.dump(plan, f)
        filepath = Path(f.name)

    try:
        loaded = read_model(filepath)
        assert loaded["name"] == "TestPlan"
        assert loaded["id"] == 1234567890123456789

        loaded["name"] = "ModifiedPlan"
        write_model(filepath, loaded)

        reloaded = read_model(filepath)
        assert reloaded["name"] == "ModifiedPlan"
    finally:
        filepath.unlink()


def test_list_model_files():
    """Test listing model files in a directory."""
    with tempfile.TemporaryDirectory() as tmpdir:
        tmppath = Path(tmpdir)

        plan1 = {"id": 111, "name": "Plan1", "masterPlan": True}
        plan2 = {"id": 222, "name": "Plan2", "masterPlan": False}

        write_model(tmppath / "Plan1.pml", plan1)
        write_model(tmppath / "Plan2.pml", plan2)

        results = list_model_files(tmppath, ".pml")
        assert len(results) == 2
        names = [r["name"] for r in results]
        assert "Plan1" in names
        assert "Plan2" in names


def test_generate_id():
    """Test that generated IDs are unique."""
    ids = {generate_id() for _ in range(100)}
    assert len(ids) == 100  # All unique
