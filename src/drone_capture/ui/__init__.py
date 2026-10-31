"""Optional terminal and desktop interfaces; core modules do not depend on them."""

from .comparison import run_comparison
from .statistics import run_statistics

__all__ = ["run_comparison", "run_statistics"]
