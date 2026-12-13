import importlib
import logging
import subprocess
import sys

import pytest

import drone_capture.logging_config as logging_config


def test_import_does_not_configure_root_logger_or_add_handlers():
    root = logging.getLogger()
    before_handlers = list(root.handlers)
    before_level = root.level
    importlib.reload(logging_config)
    assert root.handlers == before_handlers
    assert root.level == before_level


@pytest.mark.parametrize(("yaml_level", "override", "show_details", "color"), [
    (None, None, False, False),
    (None, None, False, True),
    ("DEBUG", None, True, False),
    ("INFO", "DEBUG", True, False),
])
def test_example_logs_details_to_file_and_filters_terminal(
    monkeypatch, tmp_path, yaml_level, override, show_details, color,
):
    config = f"logging: {{console_level: {yaml_level}}}\n" if yaml_level else "{}\n"
    (tmp_path / "config.yaml").write_text(config, encoding="utf-8")
    monkeypatch.delenv("DRONE_CAPTURE_LOG_LEVEL", raising=False)
    if override:
        monkeypatch.setenv("DRONE_CAPTURE_LOG_LEVEL", override)
    monkeypatch.setenv("PYTHONIOENCODING", "utf-8")
    monkeypatch.delenv("NO_COLOR", raising=False)
    monkeypatch.delenv("TTY_COMPATIBLE", raising=False)
    monkeypatch.setenv("TERM", "xterm")
    if color:
        monkeypatch.setenv("FORCE_COLOR", "1")
    else:
        monkeypatch.delenv("FORCE_COLOR", raising=False)
    result = subprocess.run(
        [sys.executable, "-c", """
import logging
from unittest.mock import patch

from drone_capture.logging_config import configure_logging
from drone_capture.hardware._photo_backend import create_photo_backend
from drone_capture.hardware._sdk import create_backend

with patch("rich.console.detect_legacy_windows", return_value=False):
    configure_logging()
    configure_logging()

from djitellopy import Tello
from tellopy._internal import tello as native

with patch.object(Tello, "__init__", lambda self, **kwargs: None):
    sdk = create_backend("192.0.2.1")
with patch.object(native.Tello, "__init__", lambda self, **kwargs: native.log.info("native command")):
    create_photo_backend()

sdk.LOGGER.info("SDK command")
sdk.LOGGER.debug("SDK response detail")
native.log.warn("native warning")
native.log.debug("native packet detail")
logging.getLogger("drone_capture.example").info("meritev končana")
logging.getLogger("drone_capture.example").error("measurement error")
"""],
        cwd=tmp_path, capture_output=True, text=True, encoding="utf-8", check=True,
    )
    [path] = (tmp_path / "data" / "logs").glob("*.log")
    recorded = path.read_text(encoding="utf-8")
    terminal = result.stdout + result.stderr
    assert ("\x1b[" in terminal) == color
    assert "\x1b[" not in recorded
    for message in ("meritev končana", "measurement error", "native warning"):
        assert terminal.count(message) == recorded.count(message) == 1
    for message in ("SDK command", "SDK response detail", "native command", "native packet detail"):
        assert recorded.count(message) == 1
        assert terminal.count(message) == int(show_details)
