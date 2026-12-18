from copy import deepcopy
import pytest
from tools.labs.mission_lab.backend.config import DEFAULTS, validate


def test_default_mission_config_is_valid():
    assert validate(deepcopy(DEFAULTS))["batch"]["trials"] == 1


@pytest.mark.parametrize("path,value", [
    (("spawn", "x"), 99),
    (("localization", "search_angular_speed"), 0),
    (("localization", "stable_samples"), 0),
    (("localization", "timeout_s"), float("nan")),
    (("batch", "trials"), 101),
])
def test_invalid_mission_config_is_rejected(path, value):
    settings = deepcopy(DEFAULTS)
    settings[path[0]][path[1]] = value
    with pytest.raises(ValueError):
        validate(settings)


def test_unknown_config_fields_are_rejected():
    settings = deepcopy(DEFAULTS)
    settings["production_publish"] = True
    with pytest.raises(ValueError):
        validate(settings)
