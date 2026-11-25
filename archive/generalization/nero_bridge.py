"""Nero-specific initialization; motion execution inherits the frozen v2 bridge."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from ablation.io import write_json,sha256
from cap.equipment import ROOT,add_pipette
from recovery.bridge import RecoveryBridge

TOOL_CONFIG=ROOT/'config/nero_tool.json'


def own_gripper_geometry(session):
    """Read only robot-owned geometry to calibrate its tool frame, never targets."""
    import omni.usd
    from pxr import Usd,UsdGeom,UsdPhysics
    stage=omni.usd.get_context().get_stage();cache=UsdGeom.XformCache()
    base=session.robot.cfg.prim_path
    flange=stage.GetPrimAtPath(base+'/gripper_flange')
    inverse=cache.GetLocalToWorldTransform(flange).GetInverse();parts=[]
    for name in ['gripper_link1','gripper_link2']:
        parent=stage.GetPrimAtPath(base+'/'+name)
        if not parent:raise ValueError('Missing Nero finger link')
        for prim in Usd.PrimRange(parent,Usd.TraverseInstanceProxies()):
            if not prim.IsA(UsdGeom.Mesh):continue
            points=np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get(),float)
            if not len(points):continue
            matrix=np.asarray(cache.GetLocalToWorldTransform(prim)*inverse)
            local=points@matrix[:3,:3]+matrix[3,:3]
            parts.append({'path':str(prim.GetPath()),'collision':prim.HasAPI(UsdPhysics.CollisionAPI),
                'vertices':len(points),'flange_local_min_m':local.min(axis=0).tolist(),
                'flange_local_max_m':local.max(axis=0).tolist()})
    if not parts:raise ValueError('No robot finger geometry available')
    return {'robot':'nero_gripper_d435','flange':str(flange.GetPath()),
        'stage_meters_per_unit':UsdGeom.GetStageMetersPerUnit(stage),'parts':parts,
        'source':'Only own robot finger geometry, composed at default closed configuration.'}


class NeroBridge(RecoveryBridge):
    def __init__(self,args):
        import torch
        from Data.task_registry import get_task_preset,get_task_timeout_seconds
        from Data.Evaluation.task_success_evaluator import build_task_evaluator,NoopEvaluator
        from Data.task_simulation_hooks import TaskSimulationHooks
        from Server.isaaclab_env_module import create_robot_simulation_session
        from isaaclab.sensors import Camera,CameraCfg
        from isaaclab.controllers import DifferentialIKController,DifferentialIKControllerCfg
        from isaacsim.core.prims import XFormPrim
        self.torch=torch;self.task=get_task_preset(args.task)
        if self.task.robot_id!='nero_gripper_d435':raise ValueError('Nero adapter requires original Nero task')
        self.path=Path(args.run).resolve()
        if not self.path.is_relative_to(ROOT) or (self.path/'ready.json').exists():raise ValueError('Invalid/new run required')
        config=Path(args.layouts).resolve()
        if not config.is_relative_to(ROOT):raise ValueError('Layouts outside project')
        row=next(p for p in json.loads(config.read_text())['placements'] if p['id']==args.layout and p['task']==args.task)
        for name in ['requests','replies','observations','private']:(self.path/name).mkdir(parents=True,exist_ok=True)
        def mark(phase):
            with (self.path/'startup_progress.jsonl').open('a') as out:
                out.write(json.dumps({'phase':phase,'wall_epoch':time.time()})+'\n')
        mark('create_original_session')
        self.session=s=create_robot_simulation_session(self.task,camera_width=640,camera_height=640,
            sim_dt=1/60,create_sensor_cameras=False,enable_sensor_capture=True,
            domain_randomization_enabled=True,domain_randomization_seed=row['scene_seed'],use_fabric=True)
        mark('sample_surface_constrained_layout')
        applied=s.scene_randomizer.sample_and_prepare_reset()
        write_json(self.path/'private/layout.json',{**row,'episode_seed':applied.episode_seed,'group_offsets':applied.group_offsets})
        self.sim,self.robot=s.sim,s.robot;self.dt=float(self.sim.cfg.dt)
        mark('first_simulation_reset')
        self.sim.reset();self.robot.reset()
        self.robot.write_joint_state_to_sim(self.robot.data.default_joint_pos,self.robot.data.default_joint_vel)
        self.robot.set_joint_position_target(self.robot.data.default_joint_pos)
        self.robot.write_data_to_sim();self.robot.update(self.dt)
        mark('create_sensor_cameras')
        self.cameras={spec.name:Camera(CameraCfg(prim_path=spec.prim_path,update_period=0,width=640,height=640,
            data_types=['rgb','distance_to_image_plane'],spawn=None)) for spec in s.camera_specs}
        self.hooks=TaskSimulationHooks(self.task,s)
        mark('build_original_evaluator')
        self.evaluator=build_task_evaluator(self.task,self.sim.device)
        if isinstance(self.evaluator,NoopEvaluator):raise ValueError('Independent evaluator required')
        self.evaluation_active=False;self.hooks.reset_episode()
        mark('second_simulation_reset')
        self.sim.reset();self.robot.update(self.dt)
        self.robot.write_joint_state_to_sim(self.robot.data.default_joint_pos,self.robot.data.default_joint_vel)
        self.robot.set_joint_position_target(self.robot.data.default_joint_pos);self.robot.write_data_to_sim()
        for i in range(20):
            mark(f'warmup_step_{i}');self.sim.step(render=True);self.robot.update(self.dt)
        mark('reset_original_evaluator')
        self.hooks.after_episode_reset();self.evaluator.reset_episode()
        self.elapsed=0.;self.target_pos=self.robot.data.body_pos_w[:,s.ee_body_id].clone()
        self.target_quat=self.robot.data.body_quat_w[:,s.ee_body_id].clone()
        self.grip=self.robot.data.joint_pos[:,s.gripper_joint_ids].clone()
        self.ik=DifferentialIKController(DifferentialIKControllerCfg(command_type='pose',ik_method='dls',
            ik_params={'lambda_val':.05}),1,self.sim.device)
        self.obs_ids=set();self.closed=False;self.actions=0;self.action_error=False;self.wrist_enabled=False
        self.commanded_force=None;self.commanded_velocity=None
        self.original_timeout=get_task_timeout_seconds(self.task)
        if args.budget is not None and not np.isclose(float(args.budget), self.original_timeout, rtol=0, atol=1e-8):
            raise ValueError('Task budget must equal the platform original deadline')
        self.timeout=self.original_timeout;self.deadline_snapshot=None
        self.hand_view=XFormPrim(self.task.robot_prim_path+'/'+self.robot.body_names[s.ee_body_id],
            name='nero_hand_render_check',reset_xform_properties=False)
        self.camera_views={spec.name:XFormPrim(spec.prim_path,name='nero_'+spec.name,
            reset_xform_properties=False) for spec in s.camera_specs}
        mark('read_own_gripper_geometry')
        geometry=own_gripper_geometry(s);write_json(self.path/'hardware_geometry.json',geometry)
        if args.hardware_only:return
        tool=json.loads(TOOL_CONFIG.read_text())
        if tool['robot']!=self.task.robot_id or tool['units']!='metres':raise ValueError('Invalid tool calibration')
        self.tool_offset=tool['tool_point_local_m']
        if len(self.tool_offset)!=3 or not np.isfinite(self.tool_offset).all():raise ValueError('Invalid tool point')
        if abs(geometry['stage_meters_per_unit']-1)>1e-9:raise ValueError('Tool calibration expects metre stage')
        if not all(p['flange_local_min_m'][2]<self.tool_offset[2]<p['flange_local_max_m'][2] for p in geometry['parts']):
            raise ValueError('Tool point is outside the measured finger length')
        write_json(self.path/'hardware_calibration.json',{'config':tool,'sha256':sha256(TOOL_CONFIG),
            'original_robot_unchanged':True,
            'executor':'inherited v2 IK and tracking guards; Nero bounded own-gravity feedforward and orientation settling'})
        write_json(self.path/'ready.json',{'task':args.task,'pid':__import__('os').getpid(),
            'robot':self.task.robot_id,'timeout_sim_s':self.timeout})
        mark('ready')

    def state(self):
        state=super().state();raw=state['finger_position_m']
        state['raw_signed_finger_position_m']=raw
        state['finger_position_m']=[abs(v) for v in raw]
        return state

    def step(self,n):
        # The original Nero uses lower arm gains than Franka. Compensate only
        # its own gravity instead of relaxing the shared tracking tolerances.
        r,s,t=self.robot,self.session,self.torch
        for _ in range(n):
            gravity=r.root_physx_view.get_gravity_compensation_forces()[:,s.arm_joint_ids]
            limits=t.minimum(r.data.joint_effort_limits[:,s.arm_joint_ids]*.4,t.full_like(gravity,20.))
            effort=t.maximum(t.minimum(gravity,limits),-limits)
            r.set_joint_effort_target(effort,joint_ids=s.arm_joint_ids)
            super().step(1)

    def dispatch(self,op,args):
        if op=='force_push':raise ValueError('Nero force-push is not validated')
        result=super().dispatch(op,args)
        if op=='rotate_tool':
            t=self.torch
            for _ in range(60):
                current=self.robot.data.body_quat_w[:,self.session.ee_body_id]
                dot=(current*self.target_quat).sum(dim=-1).abs().clamp(0,1)
                error=float(2*t.acos(dot).max())
                if error<.03:break
                self.step(1)
            if error>.08:raise RuntimeError(f'Nero orientation did not settle: {error:.4f} rad')
            result.update(robot=self.state(),orientation_error_rad=error)
        if op=='capabilities':
            result.update(tool_point_local_m=self.tool_offset,
                finger_position_convention='positive opening extensions; raw signed positions retained in state',
                hardware_adapter='generalization/nero_bridge.py',own_gravity_compensation_limit_nm=20.,
                orientation_settle_tolerance_rad=.03)
            result['actions'].remove('force_push')
        return result


def main():
    add_pipette()
    from isaaclab.app import AppLauncher
    p=argparse.ArgumentParser()
    for name in ['run','task','layout','layouts']:p.add_argument('--'+name,required=True)
    p.add_argument('--budget',type=float);p.add_argument('--hardware-only',action='store_true')
    AppLauncher.add_app_launcher_args(p);args=p.parse_args()
    from Server.isaaclab_env_module import apply_camera_launch_workarounds
    apply_camera_launch_workarounds(args);launcher=AppLauncher(args)
    try:
        import faulthandler
        faulthandler.enable();faulthandler.dump_traceback_later(60,repeat=True)
        bridge=NeroBridge(args)
        faulthandler.cancel_dump_traceback_later()
        if args.hardware_only:print(json.dumps({'hardware_geometry':str(bridge.path/'hardware_geometry.json')}),flush=True)
        else:bridge.serve()
    finally:launcher.app.close(wait_for_replicator=False)


if __name__=='__main__':main()
