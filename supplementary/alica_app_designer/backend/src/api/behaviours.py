from __future__ import annotations
"""
Behaviours API — CRUD endpoints for .beh files.
"""

from fastapi import APIRouter, HTTPException

from ..config import settings
from ..model import read_model, write_model, list_model_files, generate_id

router = APIRouter()


def _behaviours_dir():
    return settings.alica_root / settings.behaviour_dir


@router.get("")
async def list_behaviours():
    """List all behaviour files."""
    return list_model_files(_behaviours_dir(), ".beh")


@router.get("/{filename}")
async def get_behaviour(filename: str):
    """Get a single behaviour by filename."""
    filepath = _behaviours_dir() / filename
    try:
        return read_model(filepath)
    except FileNotFoundError:
        raise HTTPException(status_code=404, detail=f"Behaviour '{filename}' not found")


@router.put("/{filename}")
async def update_behaviour(filename: str, behaviour: dict):
    """Update a behaviour file."""
    filepath = _behaviours_dir() / filename
    if not filepath.exists():
        raise HTTPException(status_code=404, detail=f"Behaviour '{filename}' not found")
    write_model(filepath, behaviour)
    return read_model(filepath)


@router.post("")
async def create_behaviour(body: dict):
    """Create a new behaviour file."""
    name = body.get("name", "NewBehaviour")
    filename = f"{name}.beh"
    filepath = _behaviours_dir() / filename

    if filepath.exists():
        raise HTTPException(status_code=409, detail=f"Behaviour '{filename}' already exists")

    behaviour = {
        "blackboard": [],
        "comment": "",
        "deferring": 0,
        "eventDriven": False,
        "frequency": 30,
        "id": generate_id(),
        "implementationName": "",
        "libraryName": body.get("libraryName", ""),
        "name": name,
        "namespace": "",
        "postCondition": None,
        "preCondition": None,
        "runtimeCondition": None,
        "variables": [],
    }

    write_model(filepath, behaviour)
    return read_model(filepath)


@router.get("/{filename}/usages")
async def get_behaviour_usages(filename: str):
    """Return list of plan filenames that reference this behaviour."""
    filepath = _behaviours_dir() / filename
    if not filepath.exists():
        raise HTTPException(status_code=404, detail=f"Behaviour '{filename}' not found")

    usages = []
    plans_dir = settings.alica_root / settings.plan_dir
    if plans_dir.exists():
        for plan_file in plans_dir.glob("*.pml"):
            try:
                plan = read_model(plan_file)
                for state in plan.get("states", []):
                    for wrapper in state.get("confAbstractPlanWrappers", []):
                        ref = wrapper.get("abstractPlan", "")
                        if ref.startswith(filename + "#") or ref == filename:
                            usages.append(plan_file.name)
                            break
                    else:
                        continue
                    break
            except Exception:
                continue
    return usages


def _remove_behaviour_references(filename: str):
    """Remove all confAbstractPlanWrapper references to `filename` from every plan."""
    plans_dir = settings.alica_root / settings.plan_dir
    if not plans_dir.exists():
        return
    for plan_file in plans_dir.glob("*.pml"):
        try:
            plan = read_model(plan_file)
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
                write_model(plan_file, plan)
        except Exception:
            continue


@router.delete("/{filename}")
async def delete_behaviour(filename: str, force: bool = False):
    """Delete a behaviour file. Returns 409 with usages list if referenced, unless force=true."""
    filepath = _behaviours_dir() / filename
    if not filepath.exists():
        raise HTTPException(status_code=404, detail=f"Behaviour '{filename}' not found")

    # Check for references from plans
    usages = []
    plans_dir = settings.alica_root / settings.plan_dir
    if plans_dir.exists():
        for plan_file in plans_dir.glob("*.pml"):
            try:
                plan = read_model(plan_file)
                for state in plan.get("states", []):
                    for wrapper in state.get("confAbstractPlanWrappers", []):
                        ref = wrapper.get("abstractPlan", "")
                        if ref.startswith(filename + "#") or ref == filename:
                            usages.append(plan_file.name)
                            break
                    else:
                        continue
                    break
            except Exception:
                continue

    if usages and not force:
        raise HTTPException(
            status_code=409,
            detail={"message": f"Behaviour '{filename}' is referenced by plans", "usages": usages},
        )

    if usages and force:
        _remove_behaviour_references(filename)

    filepath.unlink()
    return None
