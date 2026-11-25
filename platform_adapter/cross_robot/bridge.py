"""Trusted simulation adapter. No target truth is returned to task programs."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import time
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from platform_adapter.cap.equipment import ROOT, add_pipette
from platform_adapter.cap.geometry import vector3
from platform_adapter.ablation.io import write_json, sha256
from platform_adapter.modular.bridge import TaskBridge
from platform_adapter.modular.trajectory import transit_profile
from platform_adapter.cross_robot.geometry import rotation, quaternion, tcp_from_ee, ee_from_tcp, gripper_state
from platform_adapter.cross_robot.kinematics import analyze_jacobian, LimitAwareIK
from platform_adapter.cross_robot.motion import MotionContract,SmoothGovernor,SettlingMonitor


class CrossRobotBridge(TaskBridge):
    def __init__(self, args):
        import torch
        from platform_adapter.cross_robot.robots import enable_experimental_robot
        self.control_profile=enable_experimental_robot(args.robot,args.robot_spec)
        from Data.task_registry import get_task_preset, get_task_timeout_seconds, with_robot
        from Data.Evaluation.task_success_evaluator import build_task_evaluator, NoopEvaluator
        from Data.task_simulation_hooks import TaskSimulationHooks
        from Data.DomainRandomization.scene_randomizer import RecordedSceneRandomization
        from Server.isaaclab_env_module import create_robot_simulation_session
        from isaaclab.sensors import Camera, CameraCfg
        from isaaclab.controllers import DifferentialIKController, DifferentialIKControllerCfg
        from isaacsim.core.prims import XFormPrim
        self.torch = torch
        self.task = with_robot(get_task_preset(args.task), args.robot, update_dataset_file=False)
        self.path = Path(args.run).resolve()
        if not self.path.is_relative_to(ROOT) or (self.path/'ready.json').exists():
            raise ValueError('New project output required')
        for name in ['requests', 'replies', 'observations', 'private']:
            (self.path/name).mkdir(parents=True, exist_ok=True)
        def mark(phase):
            with (self.path/'startup_progress.jsonl').open('a') as out:
                out.write(json.dumps({'phase':phase,'wall_epoch':time.time()})+'\n')
        mark('create_session')
        config = Path(args.layouts).resolve()
        if not config.is_relative_to(ROOT):
            raise ValueError('Layouts must be inside project')
        row = next(r for r in json.loads(config.read_text())['placements']
                   if r['task'] == args.task and r['id'] == args.layout)
        write_json(self.path/'private/layout.json', row)
        self.session = s = create_robot_simulation_session(self.task, camera_width=640,
            camera_height=640, sim_dt=1/60, create_sensor_cameras=False,
            enable_sensor_capture=True, domain_randomization_enabled=True, use_fabric=True)
        mark('session_created')
        s.scene_randomizer.prepare_recorded_scene_reset(RecordedSceneRandomization(row['group_offsets']))
        self.sim, self.robot = s.sim, s.robot
        if not self.robot.is_fixed_base:
            raise ValueError('This adapter requires a fixed base; floating-base generalized coordinates need a separate adapter')
        self.dt = float(self.sim.cfg.dt)
        self.motion_policy=getattr(args,'motion_policy','continuous')
        self.motion_contract=MotionContract()
        self.sim.reset(); self.robot.reset()
        mark('first_reset_done')
        self.robot.write_joint_state_to_sim(self.robot.data.default_joint_pos, self.robot.data.default_joint_vel)
        self.robot.set_joint_position_target(self.robot.data.default_joint_pos)
        self.robot.write_data_to_sim(); self.robot.update(self.dt)
        self.cameras = {spec.name: Camera(CameraCfg(prim_path=spec.prim_path,
            update_period=0, width=640, height=640,
            data_types=['rgb', 'distance_to_image_plane'], spawn=None)) for spec in s.camera_specs}
        self.hooks = TaskSimulationHooks(self.task, s)
        mark('cameras_created')
        self.evaluator = build_task_evaluator(self.task, self.sim.device)
        if isinstance(self.evaluator, NoopEvaluator):
            raise ValueError('Original independent evaluator required')
        self.evaluation_active = False
        self.hooks.reset_episode(); self.sim.reset(); self.robot.update(self.dt)
        mark('second_reset_done')
        self.robot.write_joint_state_to_sim(self.robot.data.default_joint_pos, self.robot.data.default_joint_vel)
        self.robot.set_joint_position_target(self.robot.data.default_joint_pos)
        self.robot.write_data_to_sim()
        for _ in range(20):
            self.sim.step(render=True); self.robot.update(self.dt)
        mark('warmup_done')
        self.hooks.after_episode_reset(); self.evaluator.reset_episode()
        self.elapsed = 0.
        self.target_pos = self.robot.data.body_pos_w[:, s.ee_body_id].clone()
        self.target_quat = self.robot.data.body_quat_w[:, s.ee_body_id].clone()
        self.grip = self.robot.data.joint_pos[:, s.gripper_joint_ids].clone()
        self.ik = DifferentialIKController(DifferentialIKControllerCfg(command_type='pose',
            ik_method='dls', ik_params={'lambda_val': .05}), 1, self.sim.device)
        self.solver = args.solver
        if self.solver == 'limit_aware':
            self.ik = LimitAwareIK(self.ik, self.robot.data.soft_joint_pos_limits[:,s.arm_joint_ids], self.dt)
        self.obs_ids = set(); self.closed = False; self.actions = 0; self.action_error = False
        self.wrist_enabled = False; self.commanded_force = None; self.commanded_velocity = None
        self.commanded_angular_velocity = None
        self.original_timeout = get_task_timeout_seconds(self.task)
        if args.budget is not None and not math.isclose(float(args.budget), self.original_timeout, rel_tol=0, abs_tol=1e-8):
            raise ValueError('Task budget must equal the platform original deadline')
        self.timeout = self.original_timeout
        self.hand_view = XFormPrim(self.own_body_prim_path(self.robot.body_names[s.ee_body_id]),
            name='cross_robot_ee', reset_xform_properties=False)
        mark('ee_view_created')
        self.camera_views = {spec.name: XFormPrim(spec.prim_path, name='cross_robot_'+spec.name,
            reset_xform_properties=False) for spec in s.camera_specs}
        self.tool = {'position_m': [0, 0, 0], 'quaternion_wxyz': [1, 0, 0, 0]}
        self.tool_path = Path(args.tool) if args.tool else None
        if self.tool_path:
            c = json.loads(self.tool_path.read_text())
            if c['robot'] != args.robot or c['reference_link'] != s.robot_spec.ee_body_pattern:
                raise ValueError('Tool calibration reference mismatch')
            self.tool = c['ee_to_tcp']
        self.gripper_units = self.read_gripper_joint_units()
        import omni.usd
        from pxr import Usd, UsdPhysics
        root=omni.usd.get_context().get_stage().GetPrimAtPath(self.task.robot_prim_path)
        self.gravity_flags={str(p.GetPath()):p.GetAttribute('physxRigidBody:disableGravity').Get()
            for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)}
        self.use_gravity_ff=not all(v is True for v in self.gravity_flags.values())
        for key,field,writer in [('joint_position_gain_scale','joint_stiffness',self.robot.write_joint_stiffness_to_sim),
                                 ('joint_velocity_gain_scale','joint_damping',self.robot.write_joint_damping_to_sim)]:
            scale=self.control_profile.get(key,1.)
            if scale!=1.:writer(getattr(self.robot.data,field)[:,s.arm_joint_ids]*scale,joint_ids=s.arm_joint_ids)
        for key,field,writer in [('gripper_position_gain_scale','joint_stiffness',self.robot.write_joint_stiffness_to_sim),
                                 ('gripper_velocity_gain_scale','joint_damping',self.robot.write_joint_damping_to_sim)]:
            scale=self.control_profile.get(key,1.)
            if scale!=1.:writer(getattr(self.robot.data,field)[:,s.gripper_joint_ids]*scale,joint_ids=s.gripper_joint_ids)
        if 'gripper_effort_limit' in self.control_profile:
            limit=self.robot.data.joint_effort_limits[:,s.gripper_joint_ids].clone()
            limit.clamp_(max=self.control_profile['gripper_effort_limit'])
            self.robot.write_joint_effort_limit_to_sim(limit,joint_ids=s.gripper_joint_ids)
        self.model_data=self.serial_model_data()
        write_json(self.path/'kinematic_model.json',self.model_data)
        from platform_adapter.cross_robot.qualification import runtime_sources
        source_identity=runtime_sources()
        source_manifest=self.path/'source_manifest.json'
        if source_manifest.exists():
            expected={k:v for k,v in json.loads(source_manifest.read_text())['files'].items() if k.startswith('platform_adapter/cross_robot/')}
            if expected!=source_identity:raise ValueError('Runtime source changed after episode snapshot')
        mark('joint_units_read')
        write_json(self.path/'hardware.json', {
            'robot_spec': asdict(s.robot_spec), 'task': self.task.task_id,
            'ee_link': self.robot.body_names[s.ee_body_id],
            'arm_joint_names': [self.robot.joint_names[j] for j in s.arm_joint_ids],
            'gripper_joint_names': [self.robot.joint_names[j] for j in s.gripper_joint_ids],
            'gripper_joint_units': self.gripper_units,
            'gripper_drive':{field:getattr(self.robot.data,field)[0,s.gripper_joint_ids].detach().cpu().tolist()
                for field in ['joint_stiffness','joint_damping','joint_effort_limits']},
            'kinematics': self.kinematic_diagnostics(), 'solver': self.solver,
            'gravity_disabled_per_body':self.gravity_flags,
            'own_gravity_feedforward_enabled':self.use_gravity_ff,
            'control_profile':self.control_profile or {'gravity_feedforward_fraction':.4,'gravity_feedforward_limit_nm':20.},
            'ee_to_tcp': self.tool, 'tool_sha256': sha256(self.tool_path) if self.tool_path else None,
            'base_position_m': self.robot.data.root_pos_w[0].detach().cpu().tolist(),
            'base_quaternion_wxyz': self.robot.data.root_quat_w[0].detach().cpu().tolist(),
            'sim_dt':self.dt,'motion_policy':self.motion_policy,'motion_contract':self.motion_contract.to_dict(),
            'runtime_sources':source_identity,
            'controller': 'world link-origin Jacobian converted from PhysX COM Jacobian; full 6D velocity feedforward; bounded own gravity; original evaluator and tracking thresholds',
        })
        qualification=getattr(args,'qualification',None)
        manifest_path=self.path/'source_manifest.json'
        kind=json.loads(manifest_path.read_text()).get('episode_kind') if manifest_path.exists() else 'calibration'
        if qualification:
            from platform_adapter.cross_robot.qualification import validate_certificate
            try:
                certificate=validate_certificate(qualification,json.loads((self.path/'hardware.json').read_text()),require_grasp=kind=='task')
                write_json(self.path/'qualification_used.json',certificate)
            except Exception as exc:
                write_json(self.path/'qualification_error.json',{'error':str(exc)})
                raise
        write_json(self.path/'ready.json', {'robot': args.robot, 'task': args.task,
            'pid': __import__('os').getpid(), 'timeout_sim_s': self.timeout})
        mark('ready')

    def own_body_prim_path(self, name):
        import omni.usd
        from pxr import Usd, UsdPhysics
        root=omni.usd.get_context().get_stage().GetPrimAtPath(self.task.robot_prim_path)
        paths=[str(p.GetPath()) for p in Usd.PrimRange(root)
               if p.GetName()==name and p.HasAPI(UsdPhysics.RigidBodyAPI)]
        if len(paths)!=1: raise ValueError('Expected one own rigid body prim: '+name)
        return paths[0]

    def state(self):
        result = super().state()
        p, q = tcp_from_ee(result['hand_position_world_m'], result['hand_quat_wxyz'], self.tool)
        spec = self.session.robot_spec; n = len(self.session.gripper_joint_ids)
        raw = result.pop('finger_position_m')
        result.update(ee_position_world_m=result['hand_position_world_m'],
            ee_quaternion_wxyz=result['hand_quat_wxyz'], tcp_position_world_m=p,
            tcp_quaternion_wxyz=q, gripper=gripper_state(raw, spec.gripper_open_positions(n),
                spec.gripper_close_positions(n), self.gripper_units))
        return result

    def read_gripper_joint_units(self):
        import omni.usd
        from pxr import Usd, UsdPhysics
        root = omni.usd.get_context().get_stage().GetPrimAtPath(self.task.robot_prim_path)
        names = [self.robot.joint_names[j] for j in self.session.gripper_joint_ids]
        units = {}
        for prim in Usd.PrimRange(root):
            if prim.GetName() not in names: continue
            if prim.IsA(UsdPhysics.PrismaticJoint): units[prim.GetName()] = 'm'
            elif prim.IsA(UsdPhysics.RevoluteJoint): units[prim.GetName()] = 'rad'
        if set(units) != set(names): raise ValueError('Cannot determine own gripper joint units')
        return [units[name] for name in names]

    def kinematic_diagnostics(self):
        r,s = self.robot,self.session
        jid = s.ee_body_id-1 if r.is_fixed_base else s.ee_body_id
        j = r.root_physx_view.get_jacobians()[0,jid,:,s.arm_joint_ids].detach().cpu().numpy()
        result=analyze_jacobian(j,r.data.joint_pos[0,s.arm_joint_ids].detach().cpu().numpy(),
            r.data.soft_joint_pos_limits[0,s.arm_joint_ids].detach().cpu().numpy())
        result['gravity_compensation_nm']=r.root_physx_view.get_gravity_compensation_forces()[0,s.arm_joint_ids].detach().cpu().tolist()
        result['ee_link_minus_com_world_m']=(r.data.body_link_pos_w[0,s.ee_body_id]-r.data.body_com_pos_w[0,s.ee_body_id]).detach().cpu().tolist()
        result['joint_velocities_rad_s']=r.data.joint_vel[0,s.arm_joint_ids].detach().cpu().tolist()
        result['joint_position_targets_rad']=r.data.joint_pos_target[0,s.arm_joint_ids].detach().cpu().tolist()
        result['joint_stiffness']=r.data.joint_stiffness[0,s.arm_joint_ids].detach().cpu().tolist()
        result['joint_damping']=r.data.joint_damping[0,s.arm_joint_ids].detach().cpu().tolist()
        result['applied_torque_nm']=r.data.applied_torque[0,s.arm_joint_ids].detach().cpu().tolist()
        result['effort_limits_nm']=r.data.joint_effort_limits[0,s.arm_joint_ids].detach().cpu().tolist()
        for field in ['joint_friction_coeff','joint_dynamic_friction_coeff','joint_viscous_friction_coeff']:
            value=getattr(r.data,field,None)
            if value is not None:result[field]=value[0,s.arm_joint_ids].detach().cpu().tolist()
        return result

    def serial_model_data(self):
        from platform_adapter.cross_robot.kinematics import jacobian_at_point
        r,s=self.robot,self.session
        j=r.root_physx_view.get_jacobians()[0,s.ee_body_id-1,:,s.arm_joint_ids].detach().cpu().numpy()
        d=(r.data.body_link_pos_w[0,s.ee_body_id]-r.data.body_com_pos_w[0,s.ee_body_id]).detach().cpu().numpy()
        state=self.state()
        return {'source':'Own robot state and measured link-origin Jacobian; no object poses',
            'assumptions':'Fixed base, serial revolute joints in ancestor order; validate through physical joint probe',
            'joint_names':[r.joint_names[i] for i in s.arm_joint_ids],
            'joint_positions_rad':state['joint_position_rad'],
            'soft_limits_rad':r.data.soft_joint_pos_limits[0,s.arm_joint_ids].detach().cpu().tolist(),
            'link_origin_jacobian':jacobian_at_point(j,d).tolist(),
            'ee_position_world_m':state['ee_position_world_m'],
            'ee_quaternion_wxyz':state['ee_quaternion_wxyz']}

    def joint_consistency_probe(self):
        """Bounded own-joint movements check Jacobian/velocity frame contracts."""
        if self.evaluation_active: raise ValueError('Joint probes are calibration-only')
        r,s,t=self.robot,self.session,self.torch
        from platform_adapter.cross_robot.planning import SerialModel
        model=SerialModel(self.model_data)
        original=self.ik; base=r.data.joint_pos[:,s.arm_joint_ids].clone()
        class JointTargets:
            def __init__(self,q): self.q=q
            def set_command(self,*args,**kwargs): pass
            def compute(self,*args,**kwargs): return self.q.clone()
        fixed=JointTargets(base);self.ik=fixed;rows=[]
        self.commanded_velocity=None
        origin=r.data.body_pos_w[:,s.ee_body_id].clone()
        try:
            for joint in range(len(s.arm_joint_ids)):
                target=base.clone();limits=r.data.soft_joint_pos_limits[:,s.arm_joint_ids]
                direction=1 if float(limits[0,joint,1]-base[0,joint])>.03 else -1
                target[0,joint]+=direction*.015
                for end,start in [(target,base),(base,target)]:
                    for step in range(24):
                        fixed.q=start+(end-start)*min(1.,(step+1)/16)
                        jid=s.ee_body_id-1
                        j_before=r.root_physx_view.get_jacobians()[:,jid,:,s.arm_joint_ids].clone()
                        q_before=r.data.joint_pos[:,s.arm_joint_ids].clone()
                        link_before=r.data.body_link_pos_w[:,s.ee_body_id].clone()
                        com_before=r.data.body_com_pos_w[:,s.ee_body_id].clone()
                        self.step(1)
                        if float(t.linalg.vector_norm(r.data.body_pos_w[:,s.ee_body_id]-origin))>.06:
                            raise RuntimeError('Own-joint calibration displacement exceeded .06m')
                        jid=s.ee_body_id-1 if r.is_fixed_base else s.ee_body_id
                        j=r.root_physx_view.get_jacobians()[:,jid,:,s.arm_joint_ids]
                        predicted=t.bmm(j,r.data.joint_vel[:,s.arm_joint_ids].unsqueeze(-1)).squeeze(-1)
                        if float(t.linalg.vector_norm(predicted))<.001: continue
                        link=r.data.body_link_vel_w[:,s.ee_body_id]
                        com=r.data.body_com_vel_w[:,s.ee_body_id]
                        dq=r.data.joint_pos[:,s.arm_joint_ids]-q_before
                        predicted_delta=t.bmm(j_before,dq.unsqueeze(-1)).squeeze(-1)
                        link_delta=r.data.body_link_pos_w[:,s.ee_body_id]-link_before
                        com_delta=r.data.body_com_pos_w[:,s.ee_body_id]-com_before
                        d=link_before-com_before
                        shifted_delta=predicted_delta[:,:3]+t.linalg.cross(predicted_delta[:,3:],d,dim=-1)
                        mp,ma=model.errors(r.data.joint_pos[0,s.arm_joint_ids].detach().cpu().numpy(),
                            r.data.body_link_pos_w[0,s.ee_body_id].detach().cpu().numpy(),
                            rotation(r.data.body_link_quat_w[0,s.ee_body_id].detach().cpu().numpy()))
                        rows.append({'joint_index':joint,'predicted_twist':predicted[0].detach().cpu().tolist(),
                            'serial_model_position_error_m':float(np.linalg.norm(mp)),
                            'serial_model_orientation_error_rad':float(np.linalg.norm(ma)),
                            'link_twist':link[0].detach().cpu().tolist(),'com_twist':com[0].detach().cpu().tolist(),
                            'link_linear_residual_m_s':float(t.linalg.vector_norm(predicted[:,:3]-link[:,:3])),
                            'com_linear_residual_m_s':float(t.linalg.vector_norm(predicted[:,:3]-com[:,:3])),
                            'link_delta_error_m':float(t.linalg.vector_norm(predicted_delta[:,:3]-link_delta)),
                            'com_delta_error_m':float(t.linalg.vector_norm(predicted_delta[:,:3]-com_delta)),
                            'shifted_link_delta_error_m':float(t.linalg.vector_norm(shifted_delta-link_delta))})
        finally:
            self.ik=original
            self.target_pos=r.data.body_pos_w[:,s.ee_body_id].clone()
            self.target_quat=r.data.body_quat_w[:,s.ee_body_id].clone()
        if not rows: raise RuntimeError('No measurable motion in own-joint probe')
        result={'scope':'Own robot joint probes before task; no object truth', 'samples':rows,
            'serial_model_max_position_error_m':max(x['serial_model_position_error_m'] for x in rows),
            'serial_model_max_orientation_error_rad':max(x['serial_model_orientation_error_rad'] for x in rows),
            'mean_link_linear_residual_m_s':float(np.mean([x['link_linear_residual_m_s'] for x in rows])),
            'mean_com_linear_residual_m_s':float(np.mean([x['com_linear_residual_m_s'] for x in rows])),
            'mean_link_delta_error_m':float(np.mean([x['link_delta_error_m'] for x in rows])),
            'mean_com_delta_error_m':float(np.mean([x['com_delta_error_m'] for x in rows])),
            'mean_shifted_link_delta_error_m':float(np.mean([x['shifted_link_delta_error_m'] for x in rows])),
            'kinematics':self.kinematic_diagnostics()}
        write_json(self.path/'joint_consistency_probe.json',result)
        return {k:v for k,v in result.items() if k!='samples'}

    def step(self, n):
        r, s, t = self.robot, self.session, self.torch
        from isaaclab.utils.math import skew_symmetric_matrix
        for _ in range(n):
            if self.evaluation_active and self.elapsed+self.dt>self.timeout+1e-8:
                raise TimeoutError('Original task simulation time limit reached')
            self.ik.set_command(t.cat([self.target_pos,self.target_quat],dim=-1))
            jid=s.ee_body_id-1
            jac=r.root_physx_view.get_jacobians()[:,jid,:,s.arm_joint_ids].clone()
            displacement=r.data.body_link_pos_w[:,s.ee_body_id]-r.data.body_com_pos_w[:,s.ee_body_id]
            # The physical joint probe verifies raw J*qdot equals COM velocity.
            # v_link = v_com + omega x (p_link-p_com).
            jac[:,:3,:]-=t.bmm(skew_symmetric_matrix(displacement),jac[:,3:,:])
            q=self.ik.compute(r.data.body_link_pos_w[:,s.ee_body_id],r.data.body_link_quat_w[:,s.ee_body_id],
                              jac,r.data.joint_pos[:,s.arm_joint_ids])
            limits=r.data.soft_joint_pos_limits[:,s.arm_joint_ids]
            q=t.maximum(t.minimum(q,limits[...,1]),limits[...,0])
            r.set_joint_position_target(q,joint_ids=s.arm_joint_ids)
            if self.commanded_velocity is not None:
                angular=self.commanded_angular_velocity if self.commanded_angular_velocity is not None else t.zeros_like(self.commanded_velocity)
                twist=t.cat([self.commanded_velocity,angular],dim=-1)
                identity=t.eye(6,device=self.sim.device).unsqueeze(0)
                solved=t.linalg.solve(t.bmm(jac,jac.transpose(1,2))+.05**2*identity,twist.unsqueeze(-1))
                qvel=t.bmm(jac.transpose(1,2),solved).squeeze(-1)
                vmax=t.minimum(r.data.joint_vel_limits[:,s.arm_joint_ids]*.5,t.full_like(qvel,1.5))
                r.set_joint_velocity_target(t.maximum(t.minimum(qvel,vmax),-vmax),joint_ids=s.arm_joint_ids)
            if self.use_gravity_ff:
                gravity=r.root_physx_view.get_gravity_compensation_forces()[:,s.arm_joint_ids]
                fraction=self.control_profile.get('gravity_feedforward_fraction',.4)
                maximum=self.control_profile.get('gravity_feedforward_limit_nm',20.)
                limit=t.minimum(r.data.joint_effort_limits[:,s.arm_joint_ids]*fraction,t.full_like(gravity,maximum))
                r.set_joint_effort_target(t.maximum(t.minimum(gravity,limit),-limit),joint_ids=s.arm_joint_ids)
            r.set_joint_position_target(self.grip,joint_ids=s.gripper_joint_ids)
            r.write_data_to_sim();self.sim.step(render=True);r.update(self.dt)
            self.hooks.after_physics_step(self.dt)
            if self.evaluation_active:
                self.elapsed+=self.dt;self.evaluator.update(self.dt)

    def own_finger_geometry(self, approach_axis_ee=(0,0,1)):
        """Only meshes belonging to this robot; live body poses, no target prims."""
        import omni.usd
        from pxr import Usd, UsdGeom
        stage = omni.usd.get_context().get_stage(); cache = UsdGeom.XformCache()
        root = stage.GetPrimAtPath(self.task.robot_prim_path)
        result = []; ee = self.state(); re = rotation(ee['ee_quaternion_wxyz'])
        pe = np.asarray(ee['ee_position_world_m'])
        axis=vector3(approach_axis_ee,2.)
        if np.linalg.norm(axis)<1e-8: raise ValueError('Approach axis required')
        axis=axis/np.linalg.norm(axis)
        names = [x for x in self.session.robot_spec.gripper_probe_body_patterns
                 if x != self.session.robot_spec.ee_body_pattern]
        for name in names:
            indices = self.robot.find_bodies(name)[0]
            if len(indices) != 1:
                raise ValueError('Expected one robot finger body: '+name)
            body_id = indices[0]
            prims = [p for p in Usd.PrimRange(root) if p.GetName() == name]
            if len(prims) != 1:
                raise ValueError('Expected one own robot finger prim: '+name)
            parent = prims[0]; inverse = cache.GetLocalToWorldTransform(parent).GetInverse()
            pb = self.robot.data.body_pos_w[0, body_id].detach().cpu().numpy()
            rb = rotation(self.robot.data.body_quat_w[0, body_id].detach().cpu().numpy())
            parts = []
            for prim in Usd.PrimRange(parent, Usd.TraverseInstanceProxies()):
                if not prim.IsA(UsdGeom.Mesh): continue
                points = np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get(), float)
                if not len(points): continue
                matrix = np.asarray(cache.GetLocalToWorldTransform(prim)*inverse)
                local = points@matrix[:3, :3] + matrix[3, :3]
                world = local@rb.T + pb
                parts.append((world-pe)@re)
            if not parts: raise ValueError('Missing own finger mesh: '+name)
            points = np.concatenate(parts)
            projection=points@axis
            result.append({'body': name, 'ee_local_body_origin_m': ((pb-pe)@re).tolist(),
                'ee_local_min_m': points.min(axis=0).tolist(),
                'ee_local_max_m': points.max(axis=0).tolist(),
                'tip_projection_max_m':float(projection.max()),
                'ee_local_tip_median_m': np.median(points[projection>=np.quantile(projection,.95)-.005], axis=0).tolist()})
        return {'robot': self.task.robot_id, 'reference_link': self.session.robot_spec.ee_body_pattern,
            'parts': result, 'state': self.state(), 'source': 'Robot-owned geometry and proprioception only',
            'approach_axis_ee':axis.tolist(),
            'stage_meters_per_unit': UsdGeom.GetStageMetersPerUnit(stage)}

    def move_tcp_pose(self, args):
        if self.motion_policy=='legacy_wait':
            result=self._move_tcp_pose_legacy(args)
            result['motion_policy']='legacy_wait'
            return result
        return self._move_tcp_pose_continuous(args)

    def _move_tcp_pose_continuous(self,args):
        if args.get('measurement_id') not in self.obs_ids:raise ValueError('Observation required')
        if self.actions>=200:raise ValueError('Action limit reached')
        self.actions+=1
        context=args.get('motion_context','unknown')
        if context not in {'empty','contact_possible','visually_held','unknown'}:raise ValueError('Unknown motion context')
        state=self.state()
        if context=='empty' and not state['gripper']['is_open']:
            raise ValueError('Empty-motion declaration requires measured open gripper and external empty-scene review')
        if context=='visually_held':
            path=self.path/'controller_state.json'
            controller=json.loads(path.read_text()) if path.exists() else {}
            if not controller.get('attempts') or controller['attempts'][-1].get('verdict')!='held':
                raise ValueError('Loaded motion requires recorded visual held assessment')
        c=self.motion_contract;p0=np.asarray(state['tcp_position_world_m']);p1=vector3(args['position_world_m'],4.)
        q0=state['tcp_quaternion_wxyz'];q1=args.get('quaternion_wxyz',q0)
        r0,r1=rotation(q0),rotation(q1)
        speed=float(args.get('speed_m_s',.25));angular=float(args.get('angular_speed_rad_s',1.))
        if not .01<=speed<=.25 or not .1<=angular<=1.5:raise ValueError('Invalid speed')
        distance=float(np.linalg.norm(p1-p0));angle=float(Rotation.from_matrix(r1@r0.T).magnitude())
        profile=transit_profile(max(distance,angle*speed/angular),speed,self.dt)
        fractions=np.r_[0.,[row[0] for row in profile]]
        slerp=Slerp([0,1],Rotation.from_matrix([r0,r1]))
        governor=SmoothGovernor(self.dt,c);monitor=SettlingMonitor(self.dt,context,c)
        previous_ep=np.asarray(state['ee_position_world_m']);previous_er=rotation(state['ee_quaternion_wxyz'])
        phase=0.;samples=[];settling=[];max_error=0.;max_angle=0.;settling_reason=None
        motion_file=self.path/'motions'/f'action_{self.actions:03}.json'
        start_elapsed=self.elapsed
        def errors(actual,p,q):
            return (float(np.linalg.norm(np.asarray(actual['tcp_position_world_m'])-p)),
                float(Rotation.from_matrix(rotation(actual['tcp_quaternion_wxyz'])@rotation(q).T).magnitude()))
        try:
            maximum_steps=math.ceil(len(profile)/c.minimum_rate)+2
            for step_index in range(maximum_steps):
                next_phase=min(float(len(profile)),phase+governor.rate)
                fraction=float(np.interp(next_phase,np.arange(len(fractions)),fractions))
                tcp_p=p0+(p1-p0)*fraction;tcp_q=quaternion(slerp(fraction).as_matrix())
                ep,eq=ee_from_tcp(tcp_p,tcp_q,self.tool)
                self.target_pos=self.torch.tensor([ep],dtype=self.torch.float32,device=self.sim.device)
                self.target_quat=self.torch.tensor([eq],dtype=self.torch.float32,device=self.sim.device)
                velocity=(np.asarray(ep)-previous_ep)/self.dt;previous_ep=np.asarray(ep)
                angular_velocity=Rotation.from_matrix(rotation(eq)@previous_er.T).as_rotvec()/self.dt;previous_er=rotation(eq)
                self.commanded_velocity=self.torch.tensor([velocity.tolist()],dtype=self.torch.float32,device=self.sim.device)
                self.commanded_angular_velocity=self.torch.tensor([angular_velocity.tolist()],dtype=self.torch.float32,device=self.sim.device)
                self.step(1);actual=self.state();error,angle_error=errors(actual,tcp_p,tcp_q)
                max_error=max(max_error,error);max_angle=max(max_angle,angle_error)
                samples.append({'fraction':fraction,'rate_scale':governor.rate,'position_error_m':error,
                    'orientation_error_rad':angle_error,'actual_tcp_m':actual['tcp_position_world_m']})
                if error>c.path_position_limit_m:raise RuntimeError(f'TCP continuous tracking error {error:.4f}m exceeds .04m')
                governor.update(error,angle_error);phase=next_phase
                if phase>=len(profile)-1e-9:break
            else:raise RuntimeError('Continuous trajectory step budget exhausted')
        except Exception as exc:
            write_json(self.path/'path_failure.json',{'error':str(exc),'start':state,'motion_policy':self.motion_policy,
                'requested_tcp_position_m':p1.tolist(),'requested_tcp_quaternion_wxyz':q1,'samples':samples,
                'terminal_kinematics':self.kinematic_diagnostics(),'actual':self.state()})
            raise
        finally:
            self.commanded_velocity=None;self.commanded_angular_velocity=None
            ids=self.session.arm_joint_ids
            self.robot.set_joint_velocity_target(self.torch.zeros_like(self.robot.data.joint_pos[:,ids]),joint_ids=ids)
            self.robot.write_data_to_sim()
        settle_steps=0
        for tick in range(math.ceil(c.settle_timeout_s/self.dt)+1):
            actual=self.state();error,angle_error=errors(actual,p1,q1)
            ids=self.session.arm_joint_ids
            utilization=float(self.torch.max(self.torch.abs(self.robot.data.joint_vel[:,ids])/
                self.robot.data.joint_vel_limits[:,ids].clamp_min(.001)))
            settling_reason=monitor.update(actual['tcp_position_world_m'],actual['tcp_quaternion_wxyz'],error,angle_error,
                utilization,actual['gripper']['normalized_opening_per_joint'])
            settling.append({'step':tick,'position_error_m':error,'orientation_error_rad':angle_error,
                'maximum_joint_speed_fraction':utilization,'gripper_opening':actual['gripper']['normalized_opening_per_joint']})
            if settling_reason or tick==math.ceil(c.settle_timeout_s/self.dt):break
            self.step(1);settle_steps+=1
        if not settling_reason:settling_reason='settle_budget_exhausted'
        actual=self.state();error,angle_error=errors(actual,p1,q1)
        record={'motion_policy':self.motion_policy,'motion_context':context,'contract':c.to_dict(),
            'nominal_trajectory_s':len(profile)*self.dt,'trajectory_s':len(samples)*self.dt,
            'settling_s':settle_steps*self.dt,'settling_stop_reason':settling_reason,
            'object_stability_verified':False,'samples':samples,'settling':settling,
            'endpoint_error_m':error,'orientation_error_rad':angle_error}
        write_json(motion_file,record)
        if error>c.endpoint_position_limit_m or angle_error>c.endpoint_angle_limit_rad:
            write_json(self.path/'last_motion_failure.json',{'requested_tcp_position_m':p1.tolist(),
                'requested_tcp_quaternion_wxyz':q1,'actual':actual,'endpoint_error_m':error,
                'orientation_error_rad':angle_error,'kinematics':self.kinematic_diagnostics(),
                'motion_policy':self.motion_policy,'settling':settling})
            raise RuntimeError(f'TCP endpoint position={error:.4f}m orientation={angle_error:.4f}rad')
        return {'robot':actual,'motion_policy':self.motion_policy,'motion_context':context,
            'maximum_tcp_tracking_error_m':max_error,'maximum_orientation_tracking_error_rad':max_angle,
            'endpoint_error_m':error,'orientation_error_rad':angle_error,'feedback_wait_steps':0,
            'nominal_trajectory_s':len(profile)*self.dt,'trajectory_s':len(samples)*self.dt,
            'rate_scaled_steps':sum(row['rate_scale']<.999 for row in samples),
            'minimum_rate_scale':min(row['rate_scale'] for row in samples),
            'settling_s':settle_steps*self.dt,'settling_stop_reason':settling_reason,
            'motion_record':str(motion_file),'settling':settling}

    def _move_tcp_pose_legacy(self, args):
        if args.get('measurement_id') not in self.obs_ids: raise ValueError('Observation required')
        if self.actions >= 200: raise ValueError('Action limit reached')
        self.actions += 1
        state = self.state(); p0 = np.asarray(state['tcp_position_world_m'])
        p1 = vector3(args['position_world_m'], 4.)
        q0 = state['tcp_quaternion_wxyz']; q1 = args.get('quaternion_wxyz', q0)
        r0, r1 = rotation(q0), rotation(q1)
        angle = Rotation.from_matrix(r1@r0.T).magnitude()
        speed = float(args.get('speed_m_s', .25)); angular = float(args.get('angular_speed_rad_s', 1.))
        if not .01 <= speed <= .25 or not .1 <= angular <= 1.5: raise ValueError('Invalid speed')
        distance = float(np.linalg.norm(p1-p0))
        # Shared bounded profile; every sample converts full TCP pose to EE pose.
        equivalent_distance = max(distance, angle*speed/angular)
        profile = transit_profile(equivalent_distance, speed, self.dt)
        slerp = Slerp([0, 1], Rotation.from_matrix([r0, r1]))
        max_error = 0.; max_angle = 0.
        previous_ep = np.asarray(state['ee_position_world_m'])
        previous_er = rotation(state['ee_quaternion_wxyz'])
        samples=[]; feedback_wait_steps=0
        try:
            for fraction, _ in profile:
                tcp_p = p0+(p1-p0)*fraction
                tcp_q = quaternion(slerp(fraction).as_matrix())
                ep, eq = ee_from_tcp(tcp_p, tcp_q, self.tool)
                self.target_pos = self.torch.tensor([ep], dtype=self.torch.float32, device=self.sim.device)
                self.target_quat = self.torch.tensor([eq], dtype=self.torch.float32, device=self.sim.device)
                # Reuse the frozen executor's bounded joint-velocity feedforward.
                # Differentiate the converted EE path, including rotation about TCP.
                velocity = (np.asarray(ep)-previous_ep)/self.dt; previous_ep = np.asarray(ep)
                self.commanded_velocity = self.torch.tensor([velocity.tolist()], dtype=self.torch.float32, device=self.sim.device)
                angular_velocity=Rotation.from_matrix(rotation(eq)@previous_er.T).as_rotvec()/self.dt
                previous_er=rotation(eq)
                self.commanded_angular_velocity=self.torch.tensor([angular_velocity.tolist()],dtype=self.torch.float32,device=self.sim.device)
                self.step(1)
                actual = self.state()
                error = float(np.linalg.norm(np.asarray(actual['tcp_position_world_m'])-tcp_p))
                angular_error = Rotation.from_matrix(rotation(actual['tcp_quaternion_wxyz'])@rotation(tcp_q).T).magnitude()
                max_error = max(max_error, error); max_angle = max(max_angle, float(angular_error))
                samples.append({'fraction':float(fraction),'desired_tcp_m':tcp_p.tolist(),
                    'actual_tcp_m':actual['tcp_position_world_m'],'position_error_m':error,
                    'orientation_error_rad':float(angular_error),
                    'kinematics':self.kinematic_diagnostics()})
                if error > .04: raise RuntimeError(f'TCP path tracking error {error:.4f}m exceeds .04m')
                # Time-scale to measured motion instead of advancing an
                # open-loop Cartesian clock while a slower robot falls behind.
                # This does not relax the existing path/endpoint thresholds.
                for wait_step in range(30):
                    if error <= .012 and angular_error <= .035:break
                    # The finite profile, 30 waits per sample and the original
                    # episode budget bound execution. Total waits across a
                    # progressing path are not evidence that progress stalled.
                    self.commanded_velocity=self.torch.zeros_like(self.commanded_velocity)
                    self.commanded_angular_velocity=self.torch.zeros_like(self.commanded_angular_velocity)
                    self.step(1);feedback_wait_steps+=1
                    actual=self.state()
                    error=float(np.linalg.norm(np.asarray(actual['tcp_position_world_m'])-tcp_p))
                    angular_error=Rotation.from_matrix(rotation(actual['tcp_quaternion_wxyz'])@rotation(tcp_q).T).magnitude()
                    max_error=max(max_error,error);max_angle=max(max_angle,float(angular_error))
                    if error>.04:raise RuntimeError(f'TCP feedback tracking error {error:.4f}m exceeds .04m')
        except Exception as exc:
            write_json(self.path/'path_failure.json',{'error':str(exc),'start':state,
                'requested_tcp_position_m':p1.tolist(),'requested_tcp_quaternion_wxyz':q1,
                'samples':samples,'actual':self.state()})
            raise
        finally:
            self.commanded_velocity = None
            self.commanded_angular_velocity = None
            ids = self.session.arm_joint_ids
            self.robot.set_joint_velocity_target(self.torch.zeros_like(self.robot.data.joint_pos[:,ids]), joint_ids=ids)
            self.robot.write_data_to_sim()
        settling=[]
        for settling_step in range(120):
            actual = self.state()
            error = float(np.linalg.norm(np.asarray(actual['tcp_position_world_m'])-p1))
            angular_error = float(Rotation.from_matrix(rotation(actual['tcp_quaternion_wxyz'])@r1.T).magnitude())
            settling.append({'step':settling_step,'position_error_m':error,'orientation_error_rad':angular_error,
                'joint_velocity_norm_rad_s':float(self.torch.linalg.vector_norm(self.robot.data.joint_vel[:,self.session.arm_joint_ids]))})
            if error < .006 and angular_error < .03: break
            self.step(1)
        if error > .015 or angular_error > .08:
            write_json(self.path/'last_motion_failure.json', {'requested_tcp_position_m':p1.tolist(),
                'requested_tcp_quaternion_wxyz':q1, 'actual':self.state(),
                'endpoint_error_m':error, 'orientation_error_rad':angular_error,
                'kinematics':self.kinematic_diagnostics(), 'solver':self.solver,'settling':settling})
            raise RuntimeError(f'TCP endpoint position={error:.4f}m orientation={angular_error:.4f}rad')
        return {'robot': self.state(), 'maximum_tcp_tracking_error_m': max_error,
            'feedback_wait_steps':feedback_wait_steps,
            'maximum_orientation_tracking_error_rad': max_angle,
            'endpoint_error_m': error, 'orientation_error_rad': angular_error,'settling':settling}

    def dispatch(self, op, args):
        if op == 'kinematic_model':return self.model_data
        if op == 'hardware_geometry': return self.own_finger_geometry(args.get('approach_axis_ee',(0,0,1)))
        if op == 'kinematic_diagnostics': return self.kinematic_diagnostics()
        if op == 'joint_consistency_probe': return self.joint_consistency_probe()
        if op in {'open_gripper','close_gripper'}:
            result=super().dispatch(op,args)
            history=[];stop='settling_limit'
            for _ in range(60):
                state=self.state();g=state['gripper']
                if (op=='open_gripper' and g['is_open']) or (op=='close_gripper' and g['is_closed_empty_reference']):
                    stop='measured_setpoint';break
                history.append(g['raw_joint_positions'])
                if op=='close_gripper' and len(history)>=12:
                    units=self.gripper_units
                    tolerances=np.array([.0001 if u=='m' else .001 for u in units])
                    if np.all(np.ptp(np.asarray(history[-12:]),axis=0)<tolerances):
                        stop='stalled_with_residual_not_contact_proof';break
                self.step(1)
            return {'robot':self.state(),'gripper_stop_condition':stop,'contact_confirmed':False}
        if op == 'move_tcp_pose': return self.move_tcp_pose(args)
        if op == 'capabilities':
            return {'robot': self.task.robot_id, 'frame': 'world', 'units': 'm,rad,wxyz',
                'tcp_axes': {'approach': '+z', 'closing': '+x'}, 'ee_to_tcp': self.tool,
                'timeout_sim_s': self.timeout, 'max_grasp_attempts': 2,
                'arm_dof':len(self.session.arm_joint_ids),'task_pose_dimension':6,
                'arbitrary_full_pose_structurally_possible':len(self.session.arm_joint_ids)>=6,
                'fixed_base_required':True,'jacobian_control_reference':'world EE link origin',
                'motion_policy':self.motion_policy,'motion_contract':self.motion_contract.to_dict(),
                'actions': ['move_tcp_pose', 'open_gripper', 'close_gripper', 'hold']}
        if op in {'force_push', 'push_relative', 'move_relative', 'move_continuous', 'rotate_tool'}:
            raise ValueError('Use canonical TCP actions in this experiment')
        return super().dispatch(op, args)


def main():
    add_pipette()
    from isaaclab.app import AppLauncher
    p = argparse.ArgumentParser()
    for name in ['run', 'task', 'robot', 'layout', 'layouts']: p.add_argument('--'+name, required=True)
    p.add_argument('--tool'); p.add_argument('--budget', type=float)
    p.add_argument('--solver', choices=['dls','limit_aware'], default='dls')
    p.add_argument('--robot-spec')
    p.add_argument('--motion-policy',choices=['legacy_wait','continuous'],default='continuous')
    p.add_argument('--qualification')
    AppLauncher.add_app_launcher_args(p); args = p.parse_args()
    from Server.isaaclab_env_module import apply_camera_launch_workarounds
    apply_camera_launch_workarounds(args); launcher = AppLauncher(args)
    try:
        import faulthandler
        faulthandler.enable(); faulthandler.dump_traceback_later(45,repeat=True)
        bridge=CrossRobotBridge(args)
        faulthandler.cancel_dump_traceback_later()
        bridge.serve()
    finally: launcher.app.close(wait_for_replicator=False)


if __name__ == '__main__': main()
