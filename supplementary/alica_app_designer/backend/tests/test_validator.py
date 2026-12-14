"""
Tests for the validator module.
"""

from pathlib import Path
import tempfile

from src.model import write_model
from src.validator import validate_plan


def test_valid_plan():
    """A well-formed plan should have no errors."""
    plan = {
        "id": 100,
        "name": "TestPlan",
        "entryPoints": [
            {"id": 1, "state": 10, "task": "TaskRepository.tsk#50", "plan": 100,
             "positionWeb": {"x": 0, "y": 0}, "name": "", "comment": "",
             "minCardinality": 0, "maxCardinality": 2147483647, "successRequired": False}
        ],
        "states": [
            {
                "id": 10, "name": "Init", "type": "State",
                "parentPlan": 100, "positionWeb": {"x": 100, "y": 100},
                "entryPoint": 1, "comment": "",
                "confAbstractPlanWrappers": [],
                "inTransitions": [], "outTransitions": [20],
                "variableBindings": [],
            },
            {
                "id": 11, "name": "Done", "type": "SuccessState",
                "parentPlan": 100, "positionWeb": {"x": 300, "y": 100},
                "entryPoint": None, "comment": "",
                "confAbstractPlanWrappers": [],
                "inTransitions": [20], "outTransitions": [],
                "variableBindings": [],
            }
        ],
        "transitions": [
            {
                "id": 20, "name": "", "comment": "",
                "condition": "conditions.cnd#999",
                "inState": 10, "outState": 11,
                "keyMapping": {"input": [], "output": []},
                "pointsWeb": [],
                "preCondition": {"id": 21, "name": "", "comment": "",
                                 "conditionString": "", "enabled": True,
                                 "quantifiers": [], "variables": []},
                "synchronisation": None,
            }
        ],
        "blackboard": [],
        "synchronisations": [],
        "variables": [],
    }

    with tempfile.TemporaryDirectory() as tmpdir:
        errors = validate_plan(plan, "plans/TestPlan.pml", Path(tmpdir))
        error_errors = [e for e in errors if e.severity == "error"]
        assert len(error_errors) == 0


def test_invalid_transition_ref():
    """Transition referencing non-existent state should produce error."""
    plan = {
        "id": 100,
        "name": "BadPlan",
        "entryPoints": [],
        "states": [
            {
                "id": 10, "name": "Only", "type": "State",
                "parentPlan": 100, "positionWeb": {"x": 0, "y": 0},
                "entryPoint": None, "comment": "",
                "confAbstractPlanWrappers": [],
                "inTransitions": [], "outTransitions": [20],
                "variableBindings": [],
            }
        ],
        "transitions": [
            {
                "id": 20, "name": "", "comment": "",
                "condition": "conditions.cnd#999",
                "inState": 10, "outState": 9999,  # non-existent!
                "keyMapping": {"input": [], "output": []},
                "pointsWeb": [],
                "preCondition": {"id": 21, "name": "", "comment": "",
                                 "conditionString": "", "enabled": True,
                                 "quantifiers": [], "variables": []},
                "synchronisation": None,
            }
        ],
        "blackboard": [],
        "synchronisations": [],
        "variables": [],
    }

    with tempfile.TemporaryDirectory() as tmpdir:
        errors = validate_plan(plan, "plans/BadPlan.pml", Path(tmpdir))
        error_msgs = [e.message for e in errors if e.severity == "error"]
        assert any("outState" in m or "9999" in m for m in error_msgs)
