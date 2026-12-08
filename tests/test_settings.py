import pytest

import settings


def write(tmp_path, text):
    p = tmp_path / "settings.yaml"
    p.write_text(text)
    return str(p)


def test_defaults_when_file_is_missing(tmp_path):
    cfg = settings.load(str(tmp_path / "missing.yaml"))
    assert cfg["web"]["port"] == 5000
    assert cfg["robot"]["radius_m"] == pytest.approx(0.20)


def test_values_override_defaults(tmp_path):
    cfg = settings.load(write(tmp_path, "driving:\n  default_speed: 0.12\n"))
    assert cfg["driving"]["default_speed"] == pytest.approx(0.12)
    assert cfg["driving"]["max_speed"] == pytest.approx(0.25)          # untouched default


@pytest.mark.parametrize("text, message", [
    ("drivng:\n  default_speed: 0.1\n", "unknown setting: drivng"),
    ("driving:\n  default_sped: 0.1\n", "unknown setting: driving.default_sped"),
    ("driving:\n  default_speed: fast\n", "must be a number"),
    ("gyro:\n  enabled: 1\n", "must be true or false"),
    ("camera:\n  size: [1280]\n", "list of 2 numbers"),
])
def test_mistakes_are_reported(tmp_path, text, message):
    with pytest.raises(settings.SettingsError, match=message):
        settings.load(write(tmp_path, text))


def test_repository_settings_are_valid():
    settings.load()
