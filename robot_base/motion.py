"""Robot-independent feedback time scaling and measured settling decisions.

Inputs are task-space errors and dimensionless actuator utilization, never a
robot name, joint count, target-object pose or a tuned hardware gain table.
"""
from collections import deque
from dataclasses import asdict,dataclass
import math
import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class MotionContract:
    path_position_limit_m: float = .04
    endpoint_position_limit_m: float = .015
    endpoint_angle_limit_rad: float = .08
    precise_position_m: float = .006
    precise_angle_rad: float = .03
    tracking_position_m: float = .012
    tracking_angle_rad: float = .035
    minimum_rate: float = .08
    rate_decrease_per_s: float = 9.
    rate_increase_per_s: float = 2.1
    empty_stable_window_s: float = .15
    contact_stable_window_s: float = .25
    settle_timeout_s: float = 2.
    stable_position_span_m: float = .0015
    stable_angle_span_rad: float = .005
    stable_gripper_span: float = .02
    stable_joint_speed_fraction: float = .05

    def __post_init__(self):
        if any(not math.isfinite(value) or value <= 0 for value in asdict(self).values()):
            raise ValueError("Motion limits and periods must be positive and finite")
        if self.minimum_rate > 1:
            raise ValueError("Minimum trajectory rate cannot exceed one")

    def to_dict(self):
        return asdict(self)


class SmoothGovernor:
    def __init__(self, dt, contract=None):
        if not math.isfinite(dt) or dt<=0:raise ValueError('Positive finite control period required')
        self.dt=dt;self.contract=contract or MotionContract();self.rate=1.

    def update(self, position_error_m, angle_error_rad):
        if not all(math.isfinite(x) and x>=0 for x in [position_error_m,angle_error_rad]):
            raise ValueError('Finite nonnegative pose errors required')
        c=self.contract
        ratio=max(position_error_m/c.tracking_position_m,angle_error_rad/c.tracking_angle_rad)
        desired=max(c.minimum_rate,min(1.,1.-.45*max(0.,ratio-.5)))
        delta=np.clip(desired-self.rate,-c.rate_decrease_per_s*self.dt,c.rate_increase_per_s*self.dt)
        self.rate=float(np.clip(self.rate+delta,c.minimum_rate,1.))
        return self.rate


class SettlingMonitor:
    """Accept stable residual inside unchanged limits; do not certify a grasp."""
    def __init__(self,dt,context='unknown',contract=None):
        if context not in {'empty','contact_possible','visually_held','unknown'}:
            raise ValueError('Unknown load context')
        if not math.isfinite(dt) or dt<=0:raise ValueError('Positive finite period required')
        self.dt=dt;self.context=context;self.contract=contract or MotionContract()
        seconds=self.contract.empty_stable_window_s if context=='empty' else self.contract.contact_stable_window_s
        self.window_steps=max(2,math.ceil(seconds/dt)+1)
        self.history=deque(maxlen=self.window_steps)

    def update(self,position,quaternion_wxyz,position_error_m,angle_error_rad,joint_speed_fraction,gripper_opening):
        c=self.contract;p=np.asarray(position,float);q=np.asarray(quaternion_wxyz,float)
        g=np.asarray(gripper_opening,float)
        values=np.r_[p,q,g,position_error_m,angle_error_rad,joint_speed_fraction]
        if p.shape!=(3,) or q.shape!=(4,) or not np.isfinite(values).all():
            raise ValueError('Finite pose and measured response required')
        precise=position_error_m<c.precise_position_m and angle_error_rad<c.precise_angle_rad
        acceptable=position_error_m<=c.endpoint_position_limit_m and angle_error_rad<=c.endpoint_angle_limit_rad
        self.history.append((p.copy(),q.copy(),position_error_m,angle_error_rad,joint_speed_fraction,g.copy()))
        if self.context=='empty' and precise:return 'precise_pose_reached'
        if not acceptable or len(self.history)<self.window_steps:return None
        # Reserve margin from the existing final acceptance boundaries.
        if position_error_m>c.endpoint_position_limit_m*.8 or angle_error_rad>c.endpoint_angle_limit_rad*.75:
            return None
        if not all(r[2]<=c.endpoint_position_limit_m*.8 and r[3]<=c.endpoint_angle_limit_rad*.75 for r in self.history):
            return None
        if self.is_stable():
            return 'stable_pose_and_gripper' if self.context!='empty' else 'stable_pose_within_acceptance'
        return None

    def is_stable(self):
        """Check measured stability independently of how far the tool is from its target."""
        if len(self.history) < self.window_steps:
            return False
        c = self.contract
        rows = list(self.history)
        span=max(float(np.linalg.norm(r[0]-rows[0][0])) for r in rows)
        r0=Rotation.from_quat(rows[0][1][[1,2,3,0]])
        angular_span=max(float((Rotation.from_quat(r[1][[1,2,3,0]])*r0.inv()).magnitude()) for r in rows)
        speeds=max(r[4] for r in rows)
        grip_stable=not rows[-1][5].size or bool(np.max(np.ptp(np.stack([r[5] for r in rows]),axis=0))<=c.stable_gripper_span)
        return (span<=c.stable_position_span_m and angular_span<=c.stable_angle_span_rad
                and speeds<=c.stable_joint_speed_fraction and grip_stable)
