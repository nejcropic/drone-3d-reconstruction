import importlib
import logging
from io import StringIO

import drone_capture.logging_config as logging_config


def test_import_does_not_configure_root_logger_or_add_handlers():
    root = logging.getLogger()
    before_handlers = list(root.handlers)
    before_level = root.level
    importlib.reload(logging_config)
    assert root.handlers == before_handlers
    assert root.level == before_level


def test_explicit_setup_is_idempotent_and_keeps_dependency_handler(monkeypatch):
    root = logging.getLogger()
    dependency = logging.getLogger("djitellopy")
    stream = StringIO()
    monkeypatch.setattr(root, "handlers", [])
    monkeypatch.setattr(logging_config.sys, "stderr", stream)
    monkeypatch.setattr(dependency, "propagate", True)

    logging_config.configure_logging()
    assert len(root.handlers) == 1
    dependency_handler_count = len(dependency.handlers)
    logging_config.configure_logging()
    assert len(root.handlers) == 1
    assert len(dependency.handlers) == dependency_handler_count
    assert dependency.propagate is False

    logging.getLogger("drone_capture.example").info("normal")
    logging.getLogger("drone_capture.example").warning("warning")
    output = stream.getvalue()
    assert "INFO drone_capture.example: normal" in output
    assert "WARNING drone_capture.example: warning" in output
