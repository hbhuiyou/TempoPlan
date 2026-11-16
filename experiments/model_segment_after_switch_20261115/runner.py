"""Run the frozen benchmark for the model active after the latest switch."""
from pathlib import Path
import sys

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT))
from agent_benchmark import study

study.STUDY = PROJECT / 'results/agent_benchmark/model_segment_after_switch_20261115'

if __name__ == '__main__':
    study.main()
