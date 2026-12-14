from __future__ import annotations
"""
Application configuration.
"""

import os
from pathlib import Path
from pydantic import model_validator
from pydantic_settings import BaseSettings


class Settings(BaseSettings):
    """Backend configuration, overridable via environment variables."""

    # Default: the turtlesim example shipped in this repo (supplementary/alica_turtlesim/etc).
    alica_root: Path = Path(
        os.environ.get(
            "ALICA_ROOT",
            str(Path(__file__).resolve().parents[3] / "alica_turtlesim" / "etc"),
        )
    )
    plan_dir: str = "plans"
    behaviour_dir: str = "behaviours"
    condition_file: str = "conditions/conditions.cnd"
    task_file: str = "tasks/TaskRepository.tsk"
    role_file: str = "roles/RoleSet.rst"

    @model_validator(mode="after")
    def _resolve_repository_files(self) -> "Settings":
        """Fall back to the single *.cnd / *.tsk / *.rst in its folder when the default name is absent.

        ALICA apps name these files differently (e.g. conditions.cnd vs ConditionRepository.cnd).
        """
        for attr in ("condition_file", "task_file", "role_file"):
            rel = Path(getattr(self, attr))
            if (self.alica_root / rel).exists():
                continue
            matches = sorted((self.alica_root / rel.parent).glob(f"*{rel.suffix}"))
            if len(matches) == 1:
                setattr(self, attr, str(matches[0].relative_to(self.alica_root)))
        return self

    # Debug proxy
    rosbridge_host: str = "localhost"
    rosbridge_port: int = 9090

    class Config:
        env_prefix = "ALICA_DESIGNER_"


settings = Settings()
