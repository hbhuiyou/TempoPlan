"""Use the existing lossless archive routine for the post-switch study."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[2]
SOURCE = PROJECT / 'experiments/current_model_seed0_100_20261115/archive_completed.py'
spec = spec_from_file_location('existing_archive', SOURCE)
archive = module_from_spec(spec)
spec.loader.exec_module(archive)
archive.STUDY = PROJECT / 'results/agent_benchmark/model_segment_20261115'
archive.DESTINATION = Path('/root/gpufree-share/CodingAgentEvaluations/model_segment_20261115')

if __name__ == '__main__':
    archive.main()
