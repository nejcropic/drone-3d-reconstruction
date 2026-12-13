"""Configure console summaries and diagnostic files for project entry points."""

from datetime import datetime
import logging
import os
from pathlib import Path

from rich.console import Console
from rich.logging import RichHandler
from rich.theme import Theme

from .config import _read_config


CONSOLE_LEVEL_ENV = "DRONE_CAPTURE_LOG_LEVEL"
_FILE_HANDLER_NAME = "drone_capture.file"
_DRONE_LOGGERS = {"djitellopy", "tellopy"}
_CONSOLE_THEME = Theme({
    "logging.level.debug": "cyan",
    "logging.level.info": "green",
    "logging.level.warning": "bold yellow",
    "logging.level.error": "bold red",
    "logging.level.critical": "bold white on red",
})


class _ConsoleHandler(RichHandler):
    def filter(self, record):
        if (self.level > logging.DEBUG and record.levelno < logging.WARNING
                and record.name.partition(".")[0] in _DRONE_LOGGERS):
            return False
        return super().filter(record)


def _configured_console_level():
    level = os.environ.get(CONSOLE_LEVEL_ENV)
    if level is None:
        try:
            settings = _read_config(Path("config.yaml")).get("logging", {})
        except FileNotFoundError:
            settings = {}
        if not isinstance(settings, dict):
            raise ValueError("logging mora biti slovar nastavitev.")
        level = settings.get("console_level", "INFO")
    if level not in ("INFO", "DEBUG"):
        raise ValueError("Nivo logiranja v terminalu mora biti INFO ali DEBUG.")
    return level


def _has_file_logging():
    return any(handler.name == _FILE_HANDLER_NAME for handler in logging.getLogger().handlers)


def configure_logging(level=None):
    """Write DEBUG logs to data/logs and show the selected detail on stderr."""
    if level is None:
        level = _configured_console_level()
    root = logging.getLogger()
    console = next((handler for handler in root.handlers if isinstance(handler, _ConsoleHandler)), None)
    if console is None:
        console = _ConsoleHandler(
            console=Console(stderr=True, theme=_CONSOLE_THEME),
            show_path=False,
            log_time_format="%H:%M:%S",
            omit_repeated_times=False,
        )
        console.setFormatter(logging.Formatter("%(name)s: %(message)s"))
    console.setLevel(level)
    if not _has_file_logging():
        directory = Path("data") / "logs"
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / f"{datetime.now():%Y%m%d_%H%M%S_%f}_{os.getpid()}.log"
        file_handler = logging.FileHandler(path, mode="x", encoding="utf-8")
        file_handler.name = _FILE_HANDLER_NAME
        file_handler.setLevel(logging.DEBUG)
        file_handler.setFormatter(logging.Formatter("%(asctime)s %(levelname)s %(name)s: %(message)s"))
        root.addHandler(file_handler)
    root.addHandler(console)
    root.setLevel(logging.DEBUG)
