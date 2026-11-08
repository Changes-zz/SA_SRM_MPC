from copy import deepcopy
import pytest
from settings import Config


@pytest.mark.parametrize("section,key,value", [
    ("model", "dt", 0), ("model", "horizon", 1),
    ("limits", "speed", [-1, 1]), ("limits", "acceleration", [1, 2]),
    ("cost", "goal_weight", -1), ("cost", "control_diagonal", [-1, .1]),
    ("simulation", "position_tolerance", 0), ("solver", "max_iterations", 0),
    ("simulation", "goal", [float("nan"), 0]),
])
def test_configuration_rejects_invalid_values(section, key, value):
    cfg = deepcopy(Config.load())
    getattr(cfg, section)[key] = value
    with pytest.raises(ValueError):
        cfg.validate()
