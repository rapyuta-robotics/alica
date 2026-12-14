from __future__ import annotations
"""
Files API — directory tree endpoint.
"""

from pathlib import Path

from fastapi import APIRouter

from ..config import settings
from ..model import read_model

router = APIRouter()

MODEL_EXTENSIONS = {
    ".pml": "plan",
    ".beh": "behaviour",
    ".cnd": "condition",
    ".tsk": "task",
    ".rst": "role",
}


def _build_tree(path: Path) -> dict:
    """Recursively build a file tree from a directory."""
    if path.is_file():
        node: dict = {"name": path.name, "type": "file"}
        ext = path.suffix
        if ext in MODEL_EXTENSIONS:
            node["modelType"] = MODEL_EXTENSIONS[ext]
        return node

    children = []
    if path.is_dir():
        for child in sorted(path.iterdir()):
            # Skip hidden files and __pycache__
            if child.name.startswith(".") or child.name == "__pycache__":
                continue
            children.append(_build_tree(child))

    return {"name": path.name, "type": "directory", "children": children}


def _inject_condition_entries(tree: dict) -> dict:
    """Replace .cnd files inside condition directories with virtual entries
    representing each individual condition parsed from the .cnd file."""
    if tree.get("type") != "directory":
        return tree
    new_children = []
    for child in tree.get("children", []):
        if child.get("type") == "file" and child["name"].endswith(".cnd"):
            # Parse the .cnd file and emit one virtual node per condition
            cnd_path = settings.alica_root / settings.condition_file
            try:
                repo = read_model(cnd_path)
                for cond in repo.get("conditions", []):
                    new_children.append({
                        "name": cond.get("name", "?"),
                        "type": "file",
                        "modelType": "condition",
                        "conditionId": str(cond.get("id", "")),
                        "cndFile": child["name"],
                    })
            except Exception:
                new_children.append(child)
        else:
            new_children.append(_inject_condition_entries(child))
    return {**tree, "children": new_children}


@router.get("")
async def get_file_tree():
    """Return the directory tree of the ALICA etc/ folder.

    Condition .cnd files are expanded into individual condition entries
    so the file browser shows each condition by name.
    """
    root = settings.alica_root
    if not root.exists():
        return {"name": "etc", "type": "directory", "children": []}
    tree = _build_tree(root)
    return _inject_condition_entries(tree)
