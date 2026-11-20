"""Launch the frozen experiment_v13 test batch without altering its policy sources."""
import sys

from pour_liquid import test_batch


test_batch.EXPERIMENT = test_batch.ROOT / "results/level2_pour_liquid/experiment_v13"
sys.argv = ["pour_liquid.test_batch", *sys.argv[1:]]
test_batch.main()
