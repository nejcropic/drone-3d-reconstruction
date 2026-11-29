"""Dispatch interactive menu choices to existing Python tools."""

from collections.abc import Callable
from pathlib import Path
import subprocess
import sys

import questionary


def run_python(root: Path, *arguments: str, stdout=None, env=None) -> None:
    subprocess.run([sys.executable, *arguments], cwd=root, stdout=stdout, check=True, env=env)


def run_menu(title: str, actions: dict[str, str | Callable[[], None]], root: Path) -> None:
    while True:
        try:
            choice = questionary.select(title, choices=[*actions, "Izhod"]).ask()
            if choice is None or choice == "Izhod":
                return
            action = actions[choice]
            if isinstance(action, str):
                run_python(root, "-m", action)
            else:
                action()
        except subprocess.CalledProcessError as error:
            print(f"Izbrani postopek se je končal z napako (izhodna koda {error.returncode}).", file=sys.stderr)
        except OSError as error:
            print(f"Izbranega postopka ni bilo mogoče izvesti: {error}", file=sys.stderr)
        except (KeyboardInterrupt, EOFError):
            return
