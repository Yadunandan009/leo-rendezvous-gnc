"""Verify the project environment: imports, solver availability, Basilisk version."""
import sys


def main() -> int:
    ok = True
    for name in ("numpy", "scipy", "matplotlib", "yaml", "cvxpy", "Basilisk"):
        try:
            mod = __import__(name)
            print(f"ok   {name:<11} {getattr(mod, '__version__', '')}")
        except ImportError as exc:
            ok = False
            print(f"FAIL {name:<11} {exc}")
    try:
        import cvxpy

        print("cvxpy solvers:", ", ".join(cvxpy.installed_solvers()))
    except ImportError:
        pass
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
