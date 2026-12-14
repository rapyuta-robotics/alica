from __future__ import annotations
"""
Plans API — CRUD endpoints for .pml files.
"""

from fastapi import APIRouter, HTTPException
from fastapi.responses import ORJSONResponse

from ..config import settings
from ..model import read_model, write_model, list_model_files, generate_id

router = APIRouter()


def _plans_dir():
    return settings.alica_root / settings.plan_dir


@router.get("")
async def list_plans():
    """List all plan files with summaries."""
    return list_model_files(_plans_dir(), ".pml")


@router.get("/{filename}")
async def get_plan(filename: str):
    """Get a single plan by filename."""
    filepath = _plans_dir() / filename
    try:
        return read_model(filepath)
    except FileNotFoundError:
        raise HTTPException(status_code=404, detail=f"Plan '{filename}' not found")


@router.put("/{filename}")
async def update_plan(filename: str, plan: dict):
    """Update a plan file."""
    filepath = _plans_dir() / filename
    if not filepath.exists():
        raise HTTPException(status_code=404, detail=f"Plan '{filename}' not found")
    write_model(filepath, plan)
    return read_model(filepath)


@router.post("")
async def create_plan(body: dict):
    """Create a new plan file."""
    name = body.get("name", "NewPlan")
    master_plan = body.get("masterPlan", False)
    filename = f"{name}.pml"
    filepath = _plans_dir() / filename

    if filepath.exists():
        raise HTTPException(status_code=409, detail=f"Plan '{filename}' already exists")

    plan_id = generate_id()
    ep_id = generate_id()
    state_id = generate_id()
    task_ref = ""

    # Try to find task repository for default task ref
    task_path = settings.alica_root / settings.task_file
    if task_path.exists():
        try:
            tasks = read_model(task_path)
            if tasks.get("tasks"):
                task = tasks["tasks"][0]
                task_ref = f"{task_path.name}#{task['id']}"
        except Exception:
            pass

    plan = {
        "blackboard": [],
        "comment": "",
        "entryPoints": [
            {
                "comment": "",
                "id": ep_id,
                "maxCardinality": 2147483647,
                "minCardinality": 0,
                "name": "Entry",
                "plan": plan_id,
                "positionWeb": {"x": 50, "y": 200},
                "state": state_id,
                "successRequired": False,
                "task": task_ref,
            }
        ],
        "frequency": 0,
        "id": plan_id,
        "implementationName": "",
        "libraryName": "",
        "masterPlan": master_plan,
        "name": name,
        "namespace": "",
        "preCondition": None,
        "runtimeCondition": None,
        "states": [
            {
                "comment": "",
                "confAbstractPlanWrappers": [],
                "entryPoint": ep_id,
                "id": state_id,
                "inTransitions": [],
                "name": "Init",
                "outTransitions": [],
                "parentPlan": plan_id,
                "positionWeb": {"x": 200, "y": 200},
                "type": "State",
                "variableBindings": [],
            }
        ],
        "synchronisations": [],
        "transitions": [],
        "utilityThreshold": 0.0,
        "variables": [],
    }

    write_model(filepath, plan)
    return read_model(filepath)


@router.get("/{filename}/usages")
async def get_plan_usages(filename: str):
    """Return list of plan filenames that reference this plan."""
    filepath = _plans_dir() / filename
    if not filepath.exists():
        raise HTTPException(status_code=404, detail=f"Plan '{filename}' not found")

    usages = []
    for other_file in _plans_dir().glob("*.pml"):
        if other_file.name == filename:
            continue
        try:
            other = read_model(other_file)
            for state in other.get("states", []):
                for wrapper in state.get("confAbstractPlanWrappers", []):
                    ref = wrapper.get("abstractPlan", "")
                    if ref.startswith(filename + "#") or ref == filename:
                        usages.append(other_file.name)
                        break
                else:
                    continue
                break
        except Exception:
            continue
    return usages


def _remove_plan_references(filename: str):
    """Remove all confAbstractPlanWrapper references to `filename` from every other plan."""
    for other_file in _plans_dir().glob("*.pml"):
        if other_file.name == filename:
            continue
        try:
            plan = read_model(other_file)
            modified = False
            for state in plan.get("states", []):
                original_len = len(state.get("confAbstractPlanWrappers", []))
                state["confAbstractPlanWrappers"] = [
                    w for w in state.get("confAbstractPlanWrappers", [])
                    if not (w.get("abstractPlan", "").startswith(filename + "#") or w.get("abstractPlan", "") == filename)
                ]
                if len(state["confAbstractPlanWrappers"]) != original_len:
                    modified = True
            if modified:
                write_model(other_file, plan)
        except Exception:
            continue


@router.delete("/{filename}")
async def delete_plan(filename: str, force: bool = False):
    """Delete a plan file. Returns 409 with usages list if referenced, unless force=true."""
    filepath = _plans_dir() / filename
    if not filepath.exists():
        raise HTTPException(status_code=404, detail=f"Plan '{filename}' not found")

    # Check for references from other plans
    usages = []
    for other_file in _plans_dir().glob("*.pml"):
        if other_file.name == filename:
            continue
        try:
            other = read_model(other_file)
            for state in other.get("states", []):
                for wrapper in state.get("confAbstractPlanWrappers", []):
                    ref = wrapper.get("abstractPlan", "")
                    if ref.startswith(filename + "#") or ref == filename:
                        usages.append(other_file.name)
                        break
                else:
                    continue
                break
        except Exception:
            continue

    if usages and not force:
        raise HTTPException(
            status_code=409,
            detail={"message": f"Plan '{filename}' is referenced by other plans", "usages": usages},
        )

    if usages and force:
        _remove_plan_references(filename)

    filepath.unlink()
    return None
