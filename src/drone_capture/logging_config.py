"""Explicit, dependency-light console logging setup for project entry points."""

import logging
import sys


def configure_logging(level=logging.INFO):
    """Configure console logging when an example starts; imports stay quiet."""
    root = logging.getLogger()
    if not root.handlers:
        handler = logging.StreamHandler(sys.stderr)
        handler.setFormatter(logging.Formatter(
            "%(asctime)s %(levelname)s %(name)s: %(message)s", datefmt="%H:%M:%S"))
        root.addHandler(handler)
    root.setLevel(level)

    # DJITelloPy owns a StreamHandler. Keep its warnings, but avoid forwarding
    # the same records to the root handler installed above.
    logging.getLogger("djitellopy").propagate = False
