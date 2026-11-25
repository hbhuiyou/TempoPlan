"""Own-robot serial-chain model and bounded, multi-start pose IK.

No target object metadata is accepted here. A model is reconstructed from a
measured link pose, joint positions, and the *link-origin* geometric Jacobian.
Serial joint order, a fixed base and revolute axes are required. Validate the
model against actual motion before using it for planning on another robot.
"""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from platform_adapter.cross_robot.geometry import rotation, quaternion


class SerialModel:
    def __init__(self, data):
        self.data = data
        self.reference_q = np.asarray(data['joint_positions_rad'], float)
        self.limits = np.asarray(data['soft_limits_rad'], float)
        self.home = np.eye(4)
        self.home[:3, :3] = rotation(data['ee_quaternion_wxyz'])
        self.home[:3, 3] = data['ee_position_world_m']
        j = np.asarray(data['link_origin_jacobian'], float)
        if j.shape != (6, len(self.reference_q)):
            raise ValueError('Expected measured 6-by-N link-origin Jacobian')
        if not np.allclose(np.linalg.norm(j[3:], axis=0), 1., atol=1e-4):
            raise ValueError('This serial model requires unit revolute joint axes')
        self.omega = j[3:].T
        self.v = j[:3].T - np.cross(self.omega, self.home[:3, 3])

    def forward(self, q):
        result = np.eye(4)
        for w, v, angle in zip(self.omega, self.v, np.asarray(q)-self.reference_q):
            r = Rotation.from_rotvec(w*angle).as_matrix()
            transform = np.eye(4); transform[:3, :3] = r
            transform[:3, 3] = (np.eye(3)-r)@np.cross(w, v)+w*(w@v)*angle
            result = result@transform
        return result@self.home

    def errors(self, q, position, orientation):
        actual = self.forward(q)
        return (actual[:3, 3]-position,
                Rotation.from_matrix(actual[:3, :3]@orientation.T).as_rotvec())

    def solve(self, position, quat, seed=None, starts=12):
        position=np.asarray(position,float); orientation=rotation(quat)
        seed=self.reference_q if seed is None else np.asarray(seed,float)
        lower=self.limits[:,0]+1e-5; upper=self.limits[:,1]-1e-5
        rng=np.random.default_rng(20261111)
        seeds=[seed,(lower+upper)/2]
        seeds += [np.clip(seed+rng.normal(0,1.2,len(seed)),lower,upper) for _ in range(max(0,starts-2))]
        best=None
        for initial in seeds[:starts]:
            def residual(q):
                p,a=self.errors(q,position,orientation)
                return np.r_[p,a*.2,1e-5*(q-seed)]
            solved=least_squares(residual,np.clip(initial,lower+1e-8,upper-1e-8),
                bounds=(lower,upper),max_nfev=200,ftol=1e-9,xtol=1e-9,gtol=1e-9)
            p,a=self.errors(solved.x,position,orientation)
            row={'joint_positions_rad':solved.x.tolist(),'position_error_m':float(np.linalg.norm(p)),
                 'orientation_error_rad':float(np.linalg.norm(a)),
                 'minimum_joint_margin_rad':float(np.min(np.minimum(solved.x-lower,upper-solved.x))),
                 'evaluations':int(solved.nfev)}
            row['feasible']=row['position_error_m']<.002 and row['orientation_error_rad']<.01
            score=row['position_error_m']+.2*row['orientation_error_rad']
            if best is None or score < best[0]:best=(score,row)
            if row['feasible']:return row
        return best[1]

    def pose(self, q):
        t=self.forward(q)
        return t[:3,3].tolist(),quaternion(t[:3,:3])


def main():
    import argparse
    import json
    from pathlib import Path
    from platform_adapter.cross_robot.geometry import ee_from_tcp
    p=argparse.ArgumentParser(description='Offline bounded IK screening from own robot model; no simulation motion')
    p.add_argument('--model',required=True);p.add_argument('--tool',required=True)
    p.add_argument('--tcp',type=float,nargs=3,required=True)
    p.add_argument('--quaternion',type=float,nargs=4,required=True,help='World TCP orientation, w x y z')
    p.add_argument('--output');p.add_argument('--starts',type=int,default=12)
    a=p.parse_args()
    if not 1<=a.starts<=64:p.error('--starts must be between1 and64')
    model=SerialModel(json.loads(Path(a.model).read_text()))
    tool=json.loads(Path(a.tool).read_text())['ee_to_tcp']
    ep,eq=ee_from_tcp(a.tcp,a.quaternion,tool)
    result=model.solve(ep,eq,starts=a.starts)
    result['interpretation']='Bounded numerical search only; failure is not proof of global unreachability. Success is not collision clearance or grasp success. Validate model against own-joint motion.'
    text=json.dumps(result,ensure_ascii=False,indent=2)+'\n'
    if a.output:
        out=Path(a.output);out.parent.mkdir(parents=True,exist_ok=True);out.write_text(text)
    print(text,end='')


if __name__=='__main__':main()
