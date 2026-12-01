from __future__ import annotations

import os
import shutil
from pathlib import Path

import pytest

PROJECT_ROOT = Path(__file__).resolve().parents[1]
SCENARIO_DIR = PROJECT_ROOT / "scenarios"
ARTIFACT_ROOT = Path(os.environ.get("AMR_ARTIFACT_DIR", PROJECT_ROOT / "artifacts" / "runs"))


@pytest.fixture(scope="session")
def scenario_dir() -> Path:
    return SCENARIO_DIR


@pytest.fixture(scope="session")
def artifact_root() -> Path:
    ARTIFACT_ROOT.mkdir(parents=True, exist_ok=True)
    return ARTIFACT_ROOT


@pytest.fixture
def scratch(request: pytest.FixtureRequest) -> Path:
    """Workspace-local scratch directory.

    Some Windows sandboxes deny access to pytest's global ``tmp_path``. Keeping
    scratch data under the repository makes the suite runnable in those
    environments and keeps test evidence inspectable.
    """
    root = PROJECT_ROOT / "artifacts" / "test-scratch" / request.node.name
    if root.exists():
        shutil.rmtree(root, ignore_errors=True)
    root.mkdir(parents=True, exist_ok=True)
    return root
