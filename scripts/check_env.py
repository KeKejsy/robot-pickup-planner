"""Smoke check for the project-local Python .venv analysis environment."""

import importlib

MODULES = ["numpy", "pandas", "scipy", "matplotlib"]


def main() -> None:
    for name in MODULES:
        mod = importlib.import_module(name)
        print(f"{name}: {getattr(mod, '__version__', 'unknown')}")


if __name__ == "__main__":
    main()
