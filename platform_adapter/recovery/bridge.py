"""Unchanged v2 robot execution; original-deadline recovery protocol wrapper."""
import argparse
import math
from dataclasses import asdict
from platform_adapter.ablation.io import write_json
from platform_adapter.modular.bridge import TaskBridge
from platform_adapter.modular.metrics import finite_metrics
from platform_adapter.cap.equipment import add_pipette


class RecoveryBridge(TaskBridge):
    def __init__(self,args):
        super().__init__(args)
        self.original_timeout = self.timeout
        requested = getattr(args, 'budget', None)
        if requested is not None and not math.isclose(float(requested), self.original_timeout, rel_tol=0, abs_tol=1e-8):
            raise ValueError('Task budget must equal the platform original deadline')
        self.timeout = self.original_timeout
        self.deadline_snapshot = None

    def step(self,n):
        for _ in range(n):
            super().step(1)
            if self.evaluation_active and self.deadline_snapshot is None and self.elapsed >= self.original_timeout-1e-8:
                self.deadline_snapshot = finite_metrics(asdict(self.evaluator.finalize()))
                self.deadline_snapshot['elapsed_sim_s'] = self.elapsed
                self.deadline_snapshot['action_error'] = self.action_error
                write_json(self.path/'private/original_deadline.json',self.deadline_snapshot)

    def dispatch(self,op,args):
        if op == 'start_evaluation' and self.evaluation_active:
            raise ValueError('Never reset evaluation between grasp attempts')
        result = super().dispatch(op,args)
        if op == 'capabilities':
            result.update(original_timeout_sim_s=self.original_timeout,protocol='recovery_round1',max_grasp_attempts=2)
        if op == 'finish' and self.deadline_snapshot is None:
            self.deadline_snapshot = finite_metrics(asdict(self.evaluator.finalize()))
            self.deadline_snapshot.update(elapsed_sim_s=self.elapsed,action_error=self.action_error)
            write_json(self.path/'private/original_deadline.json',self.deadline_snapshot)
        return result


def main():
    add_pipette()
    from isaaclab.app import AppLauncher
    p=argparse.ArgumentParser()
    for name in ['run','task','layout','layouts']:p.add_argument('--'+name,required=True)
    p.add_argument('--budget',type=float,help='Must match the platform task deadline')
    AppLauncher.add_app_launcher_args(p);args=p.parse_args()
    from Server.isaaclab_env_module import apply_camera_launch_workarounds
    apply_camera_launch_workarounds(args);launcher=AppLauncher(args)
    try:RecoveryBridge(args).serve()
    finally:launcher.app.close(wait_for_replicator=False)


if __name__=='__main__':main()
