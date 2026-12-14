from __future__ import annotations
"""
Conditions API — endpoints for the condition repository (.cnd file).
"""

from fastapi import APIRouter, HTTPException

from ..config import settings
from ..model import read_model, write_model, generate_id

router = APIRouter()


def _cond_path():
    return settings.alica_root / settings.condition_file


@router.get("")
async def get_conditions():
    """Get the full conditions repository."""
    try:
        return read_model(_cond_path())
    except FileNotFoundError:
        raise HTTPException(status_code=404, detail="Conditions file not found")


@router.get("/entries")
async def list_condition_entries():
    """List individual condition summaries for the palette."""
    try:
        repo = read_model(_cond_path())
    except FileNotFoundError:
        return []
    cond_filename = _cond_path().name
    return [
        {
            "id": str(c.get("id", "")),
            "name": c.get("name", ""),
            "filename": cond_filename,
            "blackboard": c.get("blackboard", []),
            "libraryName": c.get("libraryName", ""),
        }
        for c in repo.get("conditions", [])
    ]


@router.put("")
async def update_conditions(repo: dict):
    """Update the conditions repository."""
    filepath = _cond_path()
    if not filepath.exists():
        raise HTTPException(status_code=404, detail="Conditions file not found")
    write_model(filepath, repo)
    return read_model(filepath)


@router.post("/entries")
async def add_condition(body: dict):
    """Add a new condition entry to the repository."""
    filepath = _cond_path()
    try:
        repo = read_model(filepath)
    except FileNotFoundError:
        raise HTTPException(status_code=404, detail="Conditions file not found")

    new_condition = {
        "blackboard": body.get("blackboard", []),
        "comment": body.get("comment", ""),
        "conditionRepository": 0,
        "id": generate_id(),
        "libraryName": body.get("libraryName", ""),
        "name": body.get("name", "NewCondition"),
    }

    repo.setdefault("conditions", []).append(new_condition)
    write_model(filepath, repo)
    # Return the full repo so the frontend gets stringified IDs
    return read_model(filepath)


@router.get("/entries/{condition_id}/usages")
async def get_condition_usages(condition_id: str):
    """Return list of plan filenames that reference this condition."""
    usages = []
    plans_dir = settings.alica_root / settings.plan_dir
    if plans_dir.exists():
        for plan_file in plans_dir.glob("*.pml"):
            try:
                plan = read_model(plan_file)
                for trans in plan.get("transitions", []):
                    ref = trans.get("condition", "")
                    if f"#{condition_id}" in ref:
                        usages.append(plan_file.name)
                        break
            except Exception:
                continue
    return usages


@router.delete("/entries/{condition_id}")
async def delete_condition(condition_id: int):
    """Delete a condition entry. Fails if referenced by transitions."""
    filepath = _cond_path()
    try:
        repo = read_model(filepath)
    except FileNotFoundError:
        raise HTTPException(status_code=404, detail="Conditions file not found")

    # Check for references in plans
    usages = []
    plans_dir = settings.alica_root / settings.plan_dir
    if plans_dir.exists():
        for plan_file in plans_dir.glob("*.pml"):
            try:
                plan = read_model(plan_file)
                for trans in plan.get("transitions", []):
                    ref = trans.get("condition", "")
                    if f"#{condition_id}" in ref:
                        usages.append(plan_file.name)
                        break
            except Exception:
                continue

    if usages:
        raise HTTPException(
            status_code=409,
            detail={"message": f"Condition is referenced by transitions in plans", "usages": usages},
        )

    conditions = repo.get("conditions", [])
    repo["conditions"] = [c for c in conditions if c.get("id") != condition_id]
    write_model(filepath, repo)
    return None
