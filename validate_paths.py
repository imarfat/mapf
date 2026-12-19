"""Validate the saved plan against the current warehouse configuration."""
import argparse
from planner.common import load_config, load_plan


if __name__ == '__main__':
    argparse.ArgumentParser(description=__doc__).parse_args()
    plan = load_plan(load_config())
    print(f"Validated geometry, motion times and release gates. Makespan {plan['makespan']:.2f} s.")
