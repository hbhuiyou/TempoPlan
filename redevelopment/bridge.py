"""Existing motion/evaluation backend plus recorded observer-camera movement.

Observer camera movement and optional contact reporting are recorded. No scene
object pose, collider geometry, evaluator, actuator or motion threshold is edited.
"""
import argparse
import json
import numpy as np
from pathlib import Path
import time
from cap.equipment import add_pipette
from cap.geometry import vector3
from cross_robot.bridge import CrossRobotBridge
from ablation.io import write_json


class DevelopmentBridge(CrossRobotBridge):
    def __init__(self,args):
        self.inspection_only=bool(getattr(args,'inspection',False))
        contacts=bool(getattr(args,'contacts',False))
        if contacts and args.task!='open_the_water_bath_lid':raise ValueError('Contact diagnosis is water-bath only')
        from isaaclab.sim import SimulationCfg
        from Server.isaaclab_env_module import IsaacLabEnvironmentModule
        original_cfg=SimulationCfg.__init__
        original_home=IsaacLabEnvironmentModule.initialize_robot_home_pose
        def query_cfg(config,*positional,**keywords):
            keywords['enable_scene_query_support']=True
            original_cfg(config,*positional,**keywords)
        def home_with_observer(env):
            from redevelopment.diagnostics import install_lid_contact_reporter
            install_lid_contact_reporter()
            return original_home(env)
        if self.inspection_only:SimulationCfg.__init__=query_cfg
        if contacts:IsaacLabEnvironmentModule.initialize_robot_home_pose=home_with_observer
        try:super().__init__(args)
        finally:
            SimulationCfg.__init__=original_cfg
            IsaacLabEnvironmentModule.initialize_robot_home_pose=original_home
        if contacts:
            from redevelopment.diagnostics import ContactRecorder
            self.contact_recorder=ContactRecorder(self)

    def observe_selected(self,views,geometry):
        result=super().observe_selected(views,geometry)
        for view in getattr(self,'repositioned_observers',set()).intersection(views):
            if not geometry:continue
            # Camera setters change the USD/render pose. The independent
            # Fabric XFormPrim reader can retain the original static pose.
            p,q=self.cameras[view]._view.get_world_poses()
            xyz=p[0].detach().cpu().numpy();quat=q[0].detach().cpu().numpy()
            quat=quat/np.linalg.norm(quat);w,x,y,z=map(float,quat)
            camera=result['cameras'][view]
            camera['fabric_position_before_correction_m']=camera['position_world_m']
            camera['position_world_m']=xyz.tolist()
            camera['quat_world_from_optical_wxyz']=[-x,w,z,-y]
            camera['extrinsics_source']='camera USD view after explicit observer reposition'
        write_json(self.path/'observations'/result['measurement_id']/'observation.json',result)
        return result

    def dispatch(self,op,args):
        if self.inspection_only and op in {'start_evaluation','move_tcp_pose','open_gripper','close_gripper','set_gripper_fraction','hold'}:
            raise ValueError('Read-only inspection cannot start evaluation or move robot')
        if op=='set_gripper_fraction':
            if args.get('measurement_id') not in self.obs_ids:raise ValueError('Observation required')
            fraction=float(args['fraction'])
            if not np.isfinite(fraction) or not 0<=fraction<=1:raise ValueError('Normalized opening must be0..1')
            if self.actions>=200:raise ValueError('Action limit reached')
            spec=self.session.robot_spec;n=len(self.session.gripper_joint_ids)
            closed=np.asarray(spec.gripper_close_positions(n));opened=np.asarray(spec.gripper_open_positions(n))
            values=closed+fraction*(opened-closed)
            limits=self.robot.data.soft_joint_pos_limits[0,self.session.gripper_joint_ids].detach().cpu().numpy()
            if np.any(values<limits[:,0]-1e-6) or np.any(values>limits[:,1]+1e-6):raise ValueError('Gripper target outside own joint limits')
            self.actions+=1;self.grip=self.torch.tensor([values.tolist()],device=self.sim.device)
            self.step(24)
            return {'robot':self.state(),'normalized_command':fraction,'raw_joint_targets':values.tolist(),
                'units':self.gripper_units,'actuator_parameters_changed':False,
                'holding_confirmed':False}
        if op=='contact_diagnostics':
            if not hasattr(self,'contact_recorder'):raise ValueError('Contact reporting requires --contacts before physics initialization')
            return self.contact_recorder.summary()
        if op=='diagnostic_body_properties':
            if self.task.task_id!='open_the_water_bath_lid':raise ValueError('Water-bath failure diagnosis only')
            if args.get('measurement_id') not in self.obs_ids:raise ValueError('Observation required')
            if not str(args.get('reason','')).strip():raise ValueError('Diagnostic reason required')
            import omni.usd
            from pxr import Usd,UsdPhysics,UsdShade
            stage=omni.usd.get_context().get_stage()
            root=stage.GetPrimAtPath('/World/Water_bath_1')
            rows=[]
            for p in Usd.PrimRange(root):
                if not (p.HasAPI(UsdPhysics.RigidBodyAPI) or p.HasAPI(UsdPhysics.CollisionAPI)):continue
                attrs={}
                for a in p.GetAttributes():
                    if not a.GetName().startswith(('physics:','physx')):continue
                    v=a.Get()
                    attrs[a.GetName()]=v if isinstance(v,(str,int,float,bool,type(None))) else str(v)
                mat,_=UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial(materialPurpose='physics')
                rows.append({'prim':str(p.GetPath()),'schemas':p.GetAppliedSchemas(),
                    'physics_attributes':attrs,'physics_material':str(mat.GetPath()) if mat else None})
            view=self.sim.physics_sim_view.create_rigid_body_view('/World/Water_bath_1/root/lid')
            result={'diagnostic_only':True,'reason':args['reason'],'elapsed_sim_s':self.elapsed,
                'properties':rows,'tensor_mass_kg':view.get_masses().detach().cpu().tolist(),
                'tensor_inverse_mass':view.get_inv_masses().detach().cpu().tolist(),
                'tensor_inertia':view.get_inertias().detach().cpu().tolist(),
                'scope':'Read-only runtime physics properties; no object poses, no dynamics or collider edits'}
            # Physics defaults may explicitly use infinity (e.g. maximum
            # velocity). Preserve that meaning in strict JSON as a string.
            def strict(value):
                if isinstance(value,dict):return {k:strict(v) for k,v in value.items()}
                if isinstance(value,list):return [strict(v) for v in value]
                if isinstance(value,float) and not np.isfinite(value):return str(value)
                return value
            result=strict(result)
            write_json(self.path/'runtime_body_properties.json',result)
            return result
        if op=='own_tool_geometry':
            import omni.usd
            from pxr import Usd,UsdGeom
            stage=omni.usd.get_context().get_stage();cache=UsdGeom.XformCache()
            ee_name=self.robot.body_names[self.session.ee_body_id]
            root=stage.GetPrimAtPath(self.task.robot_prim_path)
            hands=[p for p in Usd.PrimRange(root) if p.GetName()==ee_name]
            if len(hands)!=1:raise ValueError('Unique own EE body required')
            hand=hands[0];inverse=cache.GetLocalToWorldTransform(hand).GetInverse();points=[]
            for p in Usd.PrimRange(hand,Usd.TraverseInstanceProxies()):
                if not p.IsA(UsdGeom.Mesh):continue
                xyz=np.asarray(UsdGeom.Mesh(p).GetPointsAttr().Get(),float)
                if not len(xyz):continue
                matrix=np.asarray(cache.GetLocalToWorldTransform(p)*inverse)
                points.append(xyz@matrix[:3,:3]+matrix[3,:3])
            if not points:raise ValueError('Own EE mesh missing')
            xyz=np.concatenate(points)
            result=self.own_finger_geometry()
            result['parts'].append({'body':ee_name,'ee_local_min_m':xyz.min(0).tolist(),
                'ee_local_max_m':xyz.max(0).tolist(),'source':'Own EE mesh in body-local frame; no scene object geometry'})
            return result
        if op=='diagnostic_raycast':
            if args.get('measurement_id') not in self.obs_ids:raise ValueError('Observation required')
            if not str(args.get('reason','')).strip():raise ValueError('Failure-diagnosis reason required')
            import omni.physx
            origin=vector3(args['origin_world_m'],4.)
            direction=vector3(args['direction_world'],1.)
            direction=direction/np.linalg.norm(direction)
            distance=float(args.get('maximum_distance_m',.6))
            if not 0<distance<=2:raise ValueError('Bound diagnostic ray to2m')
            hit=omni.physx.get_physx_scene_query_interface().raycast_closest(tuple(origin),tuple(direction),distance)
            result={'hit':bool(hit['hit']),'origin_world_m':origin.tolist(),'direction_world':direction.tolist(),
                'reason':args['reason'],'elapsed_sim_s':self.elapsed,'diagnostic_only':True}
            if hit['hit']:
                result.update(distance_m=float(hit['distance']),collision=str(hit['collision']),
                    rigid_body=str(hit['rigidBody']),position_world_m=list(hit['position']),normal=list(hit['normal']))
            with (self.path/'collision_rays.jsonl').open('a') as f:f.write(json.dumps(result)+'\n')
            return result
        if op=='diagnostic_raycast_all':
            if args.get('measurement_id') not in self.obs_ids:raise ValueError('Observation required')
            if not str(args.get('reason','')).strip():raise ValueError('Diagnostic reason required')
            if not self.inspection_only:raise ValueError('All-hit collision inspection is read-only only')
            import omni.physx
            origin=vector3(args['origin_world_m'],4.)
            direction=vector3(args['direction_world'],1.)
            direction=direction/np.linalg.norm(direction)
            distance=float(args.get('maximum_distance_m',.6))
            if not 0<distance<=2:raise ValueError('Bound ray to2m')
            hits=[]
            def report(hit):
                hits.append({'distance_m':float(hit.distance),'collision':str(hit.collision),
                    'rigid_body':str(hit.rigid_body),'position_world_m':list(hit.position),
                    'normal':list(hit.normal)})
                return len(hits)<64
            omni.physx.get_physx_scene_query_interface().raycast_all(tuple(origin),tuple(direction),distance,report)
            result={'hits':hits,'reason':args['reason'],'diagnostic_only':True,
                'origin_world_m':origin.tolist(),'direction_world':direction.tolist(),
                'maximum_distance_m':distance,'elapsed_sim_s':self.elapsed}
            with (self.path/'collision_rays_all.jsonl').open('a') as f:f.write(json.dumps(result)+'\n')
            return result
        if op=='set_observer_view':
            if args.get('measurement_id') not in self.obs_ids:raise ValueError('Current observation required')
            view=args.get('view','main')
            if view not in {'main','top'}:raise ValueError('Only external observer cameras may be repositioned')
            if not str(args.get('reason','')).strip():raise ValueError('Observed occlusion reason required')
            eye=vector3(args['eye_world_m'],4.);target=vector3(args['look_at_world_m'],4.)
            if np.linalg.norm(eye-target)<.1:raise ValueError('Camera eye/target too close')
            before=self.elapsed
            old_p,old_q=self.camera_views[view].get_world_poses(usd=False)
            self.cameras[view].set_world_poses_from_view(
                eyes=self.torch.tensor([eye.tolist()],dtype=self.torch.float32,device=self.sim.device),
                targets=self.torch.tensor([target.tolist()],dtype=self.torch.float32,device=self.sim.device))
            self.sim.render();self.sim.render()
            p,q=self.cameras[view]._view.get_world_poses()
            actual=p[0].detach().cpu().numpy()
            if np.linalg.norm(actual-eye)>.0001:raise RuntimeError('Rendered observer pose did not reach requested eye')
            if not hasattr(self,'repositioned_observers'):self.repositioned_observers=set()
            self.repositioned_observers.add(view)
            if self.elapsed!=before:raise RuntimeError('Observer movement advanced physics')
            record={'view':view,'reason':args['reason'],'measurement_id':args['measurement_id'],
                    'eye_world_m':eye.tolist(),'look_at_world_m':target.tolist(),
                    'old_position_world_m':old_p[0].detach().cpu().tolist(),
                    'old_usd_quaternion_wxyz':old_q[0].detach().cpu().tolist(),
                    'new_position_world_m':p[0].detach().cpu().tolist(),
                    'new_usd_quaternion_wxyz':q[0].detach().cpu().tolist(),
                    'elapsed_sim_s':self.elapsed,'epoch':time.time()}
            with (self.path/'observer_views.jsonl').open('a') as f:f.write(json.dumps(record)+'\n')
            return record
        return super().dispatch(op,args)


def main():
    add_pipette()
    from isaaclab.app import AppLauncher
    p=argparse.ArgumentParser()
    for name in ['run','task','robot','layout','layouts']:p.add_argument('--'+name,required=True)
    p.add_argument('--tool');p.add_argument('--budget',type=float);p.add_argument('--robot-spec')
    p.add_argument('--solver',choices=['dls','limit_aware'],default='limit_aware')
    p.add_argument('--motion-policy',choices=['legacy_wait','continuous'],default='continuous')
    p.add_argument('--qualification')
    p.add_argument('--inspection',action='store_true')
    p.add_argument('--contacts',action='store_true')
    AppLauncher.add_app_launcher_args(p);args=p.parse_args()
    from Server.isaaclab_env_module import apply_camera_launch_workarounds
    apply_camera_launch_workarounds(args);launcher=AppLauncher(args)
    try:DevelopmentBridge(args).serve()
    finally:launcher.app.close(wait_for_replicator=False)


if __name__=='__main__':main()
