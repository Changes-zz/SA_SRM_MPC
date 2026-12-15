"""Load read-only upstream integration modules under a private package name."""
import importlib
import importlib.util
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
NAME = '_risk_baselines_upstream_integration'
if NAME not in sys.modules:
    spec = importlib.util.spec_from_file_location(
        NAME, ROOT / 'integration' / '__init__.py',
        submodule_search_locations=[str(ROOT / 'integration')])
    package = importlib.util.module_from_spec(spec)
    sys.modules[NAME] = package
    spec.loader.exec_module(package)
settings = importlib.import_module(NAME + '.settings')
evaluation = importlib.import_module(NAME + '.evaluation')
solver = importlib.import_module(NAME + '.solver')
