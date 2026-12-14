from __future__ import annotations
"""
Tasks API — endpoints for the task repository (.tsk file).
"""

from fastapi import APIRouter, HTTPException

from ..config import settings
from ..model import read_model, write_model, generate_id

router = APIRouter()


def _task_path():
    return settings.alica_root / settings.task_file


@router.get("")
async def get_tasks():
    """Get the full task repository."""
    try:
        return read_model(_task_path())
    except FileNotFoundError:
        raise HTTPException(status_code=404, detail="Task repository not found")


@router.put("")
async def update_tasks(repo: dict):
    """Update the task repository."""
    filepath = _task_path()
    if not filepath.exists():
        raise HTTPException(status_code=404, detail="Task repository not found")
    write_model(filepath, repo)
    return read_model(filepath)


@router.post("/entries")
async def add_task(body: dict):
    """Add a new task entry."""
    filepath = _task_path()
    try:
        repo = read_model(filepath)
    except FileNotFoundError:
        raise HTTPException(status_code=404, detail="Task repository not found")

    new_task = {
        "comment": body.get("comment", ""),
        "id": generate_id(),
        "name": body.get("name", "NewTask"),
        "taskRepository": repo.get("id", 0),
    }

    repo.setdefault("tasks", []).append(new_task)
    write_model(filepath, repo)
    return new_task


@router.delete("/entries/{task_id}")
async def delete_task(task_id: int):
    """Delete a task entry."""
    filepath = _task_path()
    try:
        repo = read_model(filepath)
    except FileNotFoundError:
        raise HTTPException(status_code=404, detail="Task repository not found")

    tasks = repo.get("tasks", [])
    repo["tasks"] = [t for t in tasks if t.get("id") != task_id]
    write_model(filepath, repo)
    return None
