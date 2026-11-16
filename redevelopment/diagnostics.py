"""Optional contact measurements; no object pose targets or physics changes."""
import json
import numpy as np
from ablation.io import write_json


def install_lid_contact_reporter():
    """Apply reporting before the first physics reset, only on the lid body."""
    import omni.usd
    from pxr import PhysxSchema
    p=omni.usd.get_context().get_stage().GetPrimAtPath('/World/Water_bath_1/root/lid')
    if not p.IsValid():raise ValueError('Water-bath lid missing')
    PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr().Set(0.)


class ContactRecorder:
    def __init__(self,bridge):
        import omni.physx
        self.bridge=bridge;self.pairs={};self.errors=[]
        self.subscription=omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(self.report)
        # Wildcard paths for an articulation can resolve to an empty filter.
        # Resolve each own rigid body explicitly; the bath filter is separate.
        filters=[bridge.own_body_prim_path(name) for name in bridge.robot.body_names]
        filters.append('/World/Water_bath_1/root/root_0')
        self.view=bridge.sim.physics_sim_view.create_rigid_contact_view(
            '/World/Water_bath_1/root/lid',filters,256)
        write_json(bridge.path/'contact_instrumentation.json',{
            'diagnostic_only':True,'bodies':['/World/Water_bath_1/root/lid'],
            'installed_before_first_physics_reset':True,'threshold':0.,
            'scope':'Read-only contact reporting; original geometry, solver, mass and actuator settings',
            'requires_positive_control':True})

    def report(self,headers,data):
        from pxr import PhysicsSchemaTools
        try:
            for h in headers:
                actors=[str(PhysicsSchemaTools.intToSdfPath(a)) for a in [h.actor0,h.actor1]]
                if '/World/Water_bath_1/root/lid' not in actors:continue
                cols=[str(PhysicsSchemaTools.intToSdfPath(a)) for a in [h.collider0,h.collider1]]
                points=[]
                for i in range(h.contact_data_offset,h.contact_data_offset+h.num_contact_data):
                    d=data[i];points.append({'normal':list(d.normal),'impulse_ns':list(d.impulse),
                        'separation_m':float(d.separation)})
                row={'actors':actors,'colliders':cols,'contacts':points,'elapsed_sim_s':self.bridge.elapsed}
                with (self.bridge.path/'contact_diagnostics.jsonl').open('a') as f:f.write(json.dumps(row)+'\n')
                key=' | '.join(sorted(cols));entry=self.pairs.setdefault(key,
                    {'reports':0,'contact_points':0,'max_impulse_ns':0.,'last_sim_s':None})
                entry['reports']+=1;entry['contact_points']+=len(points);entry['last_sim_s']=self.bridge.elapsed
                entry['max_impulse_ns']=max([entry['max_impulse_ns']]+[float(np.linalg.norm(p['impulse_ns'])) for p in points])
        except Exception as exc:self.errors.append(str(exc))

    def summary(self):
        result={'pairs':self.pairs,'errors':self.errors,'elapsed_sim_s':self.bridge.elapsed,
            'diagnostic_only':True,'valid_only_with_positive_contact_reports':True}
        try:
            result['tensor_sensor_paths']=self.view.sensor_paths
            result['tensor_filter_paths']=self.view.filter_paths
            result['net_contact_force_n']=self.view.get_net_contact_forces(self.bridge.dt).detach().cpu().tolist()
            result['contact_force_matrix_n']=self.view.get_contact_force_matrix(self.bridge.dt).detach().cpu().tolist()
            force,_,normal,separation,counts,starts=self.view.get_contact_data(self.bridge.dt)
            force=force.detach().cpu().numpy();normal=normal.detach().cpu().numpy()
            separation=separation.detach().cpu().numpy();counts=counts.detach().cpu().numpy()
            starts=starts.detach().cpu().numpy();details=[]
            for j,path in enumerate(self.view.filter_paths[0]):
                start=int(starts[0,j]);count=int(counts[0,j])
                if count==0:continue
                if start<0 or start+count>len(force):raise ValueError('Contact buffer bounds')
                rows=[{'normal_force_n':float(force[i,0]),'normal':normal[i].tolist(),
                    'separation_m':float(separation[i,0])} for i in range(start,start+count)]
                details.append({'other_body':path,'contacts':rows})
            result['tensor_contact_details']=details
            result['world_contact_points_exposed']=False
        except Exception as exc:result['tensor_error']=str(exc)
        write_json(self.bridge.path/'contact_summary.json',result)
        return result
