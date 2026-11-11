"""DOF-independent kinematic diagnostics and a bounded null-space objective."""
import numpy as np


def jacobian_at_point(jacobian, displacement_from_reference):
    """Shift a world geometric Jacobian from reference to another point."""
    j=np.asarray(jacobian,float);d=np.asarray(displacement_from_reference,float)
    if j.ndim!=2 or j.shape[0]!=6 or d.shape!=(3,): raise ValueError('Expected 6-by-N Jacobian and world displacement')
    skew=np.array([[0,-d[2],d[1]],[d[2],0,-d[0]],[-d[1],d[0],0]])
    result=j.copy();result[:3]-=skew@j[3:]
    return result


def analyze_jacobian(jacobian, joints, limits):
    j, q, bounds = [np.asarray(v, float) for v in (jacobian, joints, limits)]
    if j.ndim != 2 or j.shape[0] != 6 or j.shape[1] != len(q) or bounds.shape != (len(q), 2):
        raise ValueError('Expected 6-by-N Jacobian, N joints and N-by-2 limits')
    sv = np.linalg.svd(j, compute_uv=False)
    rank = int(np.linalg.matrix_rank(j, tol=1e-4))
    return {'arm_dof': len(q), 'jacobian_shape': list(j.shape),
            'jacobian_singular_values': sv.tolist(), 'rank_at_1e_minus_4': rank,
            'instantaneous_nullity': len(q)-rank,
            'joint_positions_rad': q.tolist(), 'soft_limits_rad': bounds.tolist(),
            'lower_margin_rad': (q-bounds[:,0]).tolist(),
            'upper_margin_rad': (bounds[:,1]-q).tolist(),
            'rank_note': 'Numerical local rank in the current mixed-unit world Jacobian, not global reachability.'}


def limit_avoidance_velocity(jacobian, joints, limits, maximum_speed=.8):
    j, q, bounds = [np.asarray(v, float) for v in (jacobian, joints, limits)]
    analyze_jacobian(j,q,bounds)
    half = (bounds[:,1]-bounds[:,0])/2
    if np.any(half <= 0): raise ValueError('Invalid joint range')
    normalized = (q-bounds.mean(axis=1))/half
    # Only bias the outer 30% of each half-range. The exact SVD projector
    # prevents this secondary objective from consuming full-rank task motion.
    inward = -np.sign(normalized)*np.clip((np.abs(normalized)-.7)/.3,0,1)*maximum_speed
    projector = np.eye(len(q))-np.linalg.pinv(j,rcond=1e-4)@j
    velocity = projector@inward
    scale = max(1.,float(np.max(np.abs(velocity)))/maximum_speed)
    return velocity/scale


class LimitAwareIK:
    def __init__(self, inner, limits, dt):
        self.inner, self.limits, self.dt = inner, limits, dt

    def set_command(self, *args, **kwargs):
        return self.inner.set_command(*args, **kwargs)

    def compute(self, position, quaternion, jacobian, joint_positions):
        result = self.inner.compute(position,quaternion,jacobian,joint_positions)
        for i in range(len(joint_positions)):
            velocity = limit_avoidance_velocity(jacobian[i].detach().cpu().numpy(),
                joint_positions[i].detach().cpu().numpy(),self.limits[i].detach().cpu().numpy())
            result[i] += result.new_tensor(velocity)*self.dt
        return result
