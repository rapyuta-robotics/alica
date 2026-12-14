from __future__ import annotations
"""
ALICA App Designer — Backend API

FastAPI application entry point.
"""

from pathlib import Path

from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware

from .api.plans import router as plans_router
from .api.behaviours import router as behaviours_router
from .api.conditions import router as conditions_router
from .api.tasks import router as tasks_router
from .api.files import router as files_router
from .api.validate import router as validate_router
from .api.debug_ws import router as debug_router
from .config import settings

app = FastAPI(
    title="ALICA App Designer API",
    version="0.1.0",
    description="Backend API for the ALICA App Designer — model I/O, validation, and debug proxy",
)

# CORS for frontend dev server
app.add_middleware(
    CORSMiddleware,
    allow_origins=["http://localhost:5173", "http://127.0.0.1:5173"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Mount routers
app.include_router(plans_router, prefix="/api/plans", tags=["plans"])
app.include_router(behaviours_router, prefix="/api/behaviours", tags=["behaviours"])
app.include_router(conditions_router, prefix="/api/conditions", tags=["conditions"])
app.include_router(tasks_router, prefix="/api/tasks", tags=["tasks"])
app.include_router(files_router, prefix="/api/files", tags=["files"])
app.include_router(validate_router, prefix="/api/validate", tags=["validation"])
app.include_router(debug_router, tags=["debug"])


@app.get("/api/config")
async def get_config():
    """Return the active workspace configuration."""
    return {
        "alicaRoot": str(settings.alica_root),
        "planDir": settings.plan_dir,
        "behaviourDir": settings.behaviour_dir,
        "conditionFile": settings.condition_file,
        "taskFile": settings.task_file,
        "roleFile": settings.role_file,
    }
