from __future__ import annotations
"""
Validation API — referential integrity checks.
"""

from fastapi import APIRouter

from ..config import settings
from ..model import read_model
from ..validator import validate_plan, validate_all

router = APIRouter()


@router.post("")
async def validate_models(body: dict):
    """Run validation on ALICA model files."""
    scope = body.get("scope", "all")
    target = body.get("target")

    if scope == "all":
        errors = validate_all(settings.alica_root)
    elif scope == "plan" and target:
        filepath = settings.alica_root / settings.plan_dir / target
        plan = read_model(filepath)
        errors = validate_plan(plan, f"plans/{target}", settings.alica_root)
    else:
        errors = validate_all(settings.alica_root)

    return {
        "valid": len([e for e in errors if e.severity == "error"]) == 0,
        "errors": [e.to_dict() for e in errors],
    }
