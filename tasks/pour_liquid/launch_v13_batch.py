"""Launch the frozen formal test batch for the experiment passed with --experiment."""
import sys

from tasks.pour_liquid import test_batch


def main():
    if "--experiment" not in sys.argv[1:]:
        raise SystemExit(
            "Pass --experiment results/<experiment>; see AGENTS.md for the success-record gate.")
    sys.argv = ["tasks.pour_liquid.test_batch", *sys.argv[1:]]
    test_batch.main()


if __name__ == "__main__":
    main()
