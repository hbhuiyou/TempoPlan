"""Reusable robot skills: no scene/task identifiers or object coordinates.

The planner supplies sensor-derived targets, orientation and clearance. These
skills reuse control rather than claiming universal semantic task knowledge.
"""
import json
import math
import time
from pathlib import Path
import numpy as np
from platform_adapter.cap.client import RobotAPI
from platform_adapter.cap.geometry import vector3, rotation
from platform_adapter.ablation.io import write_json


class MotionSkills:
    def __init__(self, run, measurement_id):
        self.run=Path(run)
        self.api=RobotAPI(run)
        self.measurement_id=measurement_id
        self.capabilities=self.api.call('capabilities')
        self.tool_offset=np.array(self.capabilities['tool_point_local_m'])

    def state(self):return self.api.call('state')

    def _log(self,name,args,body):
        start=time.monotonic()
        record={'skill':name,'args':args,'measurement_id':self.measurement_id}
        try:
            result=body();record['result']=result;return result
        except Exception as exc:
            record['error']=str(exc);raise
        finally:
            record['wall_seconds']=time.monotonic()-start
            with (self.run/'skills.jsonl').open('a') as stream:
                stream.write(json.dumps(record,ensure_ascii=False,allow_nan=False)+'\n')

    def move(self,delta_m,speed=.20):
        delta=vector3(delta_m,.8)
        def execute():
            count=max(1,math.ceil(float(np.linalg.norm(delta))/.095))
            for _ in range(count):self.api.move_relative((delta/count).tolist(),self.measurement_id,speed)
            return self.state()
        return self._log('move',{'delta_m':delta.tolist(),'speed':speed},execute)

    def move_continuous(self,delta_m,speed=.25):
        delta=vector3(delta_m,.8)
        return self._log('move_continuous',{'delta_m':delta.tolist(),'speed':speed},
            lambda:self.api.call('move_continuous',xyz_m=delta.tolist(),speed_m_s=speed,
                                 measurement_id=self.measurement_id))

    def move_to(self,position_world_m,speed=.20,tolerance=.008,continuous=False):
        target=vector3(position_world_m,4.)
        if not .001<=tolerance<=.015:raise ValueError('Invalid positional tolerance')
        def execute():
            for _ in range(24):
                state=self.state();delta=target-np.array(state['hand_position_world_m'])
                distance=float(np.linalg.norm(delta))
                if distance<=tolerance:return state
                if continuous:self.move_continuous(delta*min(1.,.8/distance),speed)
                else:self.api.move_relative((delta*min(1.,.095/distance)).tolist(),self.measurement_id,speed)
            raise RuntimeError('move_to did not converge')
        return self._log('move_to',{'target_world_m':target.tolist(),'speed':speed,'tolerance_m':tolerance,'continuous':continuous},execute)

    def push(self,delta_m,speed=.05,tracking_lead_m=.015):
        delta=vector3(delta_m,.30)
        def execute():
            count=max(1,math.ceil(float(np.linalg.norm(delta))/.095));result=None
            for _ in range(count):
                result=self.api.call('push_relative',xyz_m=(delta/count).tolist(),
                    speed_m_s=speed,tracking_lead_m=tracking_lead_m,measurement_id=self.measurement_id)
                if not result['completed']:break
            return result
        return self._log('push',{'delta_m':delta.tolist(),'speed':speed,'tracking_lead_m':tracking_lead_m},execute)

    def rotate(self,rotation_vector_rad):
        vector=vector3(rotation_vector_rad,math.pi)
        def execute():
            count=max(1,math.ceil(float(np.linalg.norm(vector))/.30))
            for _ in range(count):self.api.rotate_tool((vector/count).tolist(),self.measurement_id)
            return self.state()
        return self._log('rotate',{'world_axis_angle_rad':vector.tolist()},execute)

    def force_push(self,direction=(0,0,-1),force_n=10.,travel_m=.10,seconds=1.):
        """Bounded commanded wrench, not a measured contact force."""
        args={'direction':list(direction),'force_n':force_n,'travel_m':travel_m,'seconds':seconds}
        return self._log('force_push',args,lambda:self.api.call('force_push',
            measurement_id=self.measurement_id,**args))

    def hand_for_tool_point(self,point_world_m):
        state=self.state()
        return np.array(point_world_m)-rotation(state['hand_quat_wxyz'])@self.tool_offset

    def approach(self,point_world_m,clearance_m=.05,speed=.25,continuous=False,direction_world=(0,0,1)):
        if not .01<=clearance_m<=.25:raise ValueError('Invalid approach clearance')
        point=vector3(point_world_m,4.)
        direction=np.asarray(direction_world,float)
        if direction.shape!=(3,) or not np.isfinite(direction).all() or np.linalg.norm(direction)<1e-8:
            raise ValueError('Invalid approach direction')
        direction=direction/np.linalg.norm(direction)
        def execute():
            target=self.hand_for_tool_point(point)+direction*clearance_m
            hand=self.state()['hand_position_world_m']
            if np.allclose(direction,[0,0,1]):
                self.move_to([hand[0],hand[1],max(hand[2],target[2])],speed,continuous=continuous)
            return self.move_to(target,speed,continuous=continuous)
        return self._log('approach',{'tool_target_world_m':point.tolist(),'clearance_m':clearance_m,
            'direction_world':direction.tolist(),'continuous':continuous},execute)

    def descend(self,point_world_m,speed=.12,continuous=False):
        point=vector3(point_world_m,4.)
        return self._log('descend',{'tool_target_world_m':point.tolist()},
                         lambda:self.move_to(self.hand_for_tool_point(point),speed,continuous=continuous))

    def gripper(self,closed):
        if not isinstance(closed,bool):raise ValueError('closed must be boolean')
        if not closed and min(self.state()['finger_position_m'])>=.035:
            return {'status':'already_open','robot':self.state()}
        return self._log('close' if closed else 'open',{},
            lambda:self.api.close_gripper(self.measurement_id) if closed else self.api.open_gripper(self.measurement_id))

    def grasp(self,point_world_m,clearance_m=.05,descent_speed=.12,continuous=False,approach_direction_world=(0,0,1)):
        def execute():
            self.gripper(False);self.approach(point_world_m,clearance_m,continuous=continuous,
                direction_world=approach_direction_world)
            self.descend(point_world_m,descent_speed,continuous=continuous);self.gripper(True)
            return self.grasp_evidence()
        return self._log('grasp',{'tool_target_world_m':list(point_world_m),'clearance_m':clearance_m,
            'approach_direction_world':list(approach_direction_world),'descent_speed':descent_speed,
            'continuous':continuous},execute)

    def grasp_evidence(self):
        state=self.state()
        # Nonempty aperture is evidence, never proof of object retention.
        return {'robot':state,'finger_aperture_m':sum(state['finger_position_m']),
                'contact_confirmed':False,'requires_visual_lift_check':True}

    def lift(self,height_m=.05,speed=.25,continuous=False):
        if not .005<=height_m<=.25:raise ValueError('Invalid lift height')
        return self._log('lift',{'height_m':height_m},
            lambda:self.move_continuous([0,0,height_m],speed) if continuous else self.move([0,0,height_m],speed))

    def hold(self,seconds=.5):
        if not math.isfinite(seconds) or not 0<=seconds<=4:raise ValueError('Invalid hold')
        def execute():
            remaining=seconds
            while remaining>1e-8:
                duration=min(2.,remaining);self.api.hold(duration,self.measurement_id);remaining-=duration
            return self.state()
        return self._log('hold',{'seconds':seconds},execute)

    def place(self,point_world_m,clearance_m=.05,descent_speed=.12,retreat_m=None,continuous=False):
        retreat=clearance_m if retreat_m is None else float(retreat_m)
        if not .005<=retreat<=.25:raise ValueError('Invalid release retreat')
        def execute():
            self.approach(point_world_m,clearance_m,continuous=continuous)
            self.descend(point_world_m,descent_speed,continuous=continuous)
            self.gripper(False);return self.lift(retreat,continuous=continuous)
        return self._log('place',{'tool_target_world_m':list(point_world_m)},execute)

    def press(self,point_world_m,direction=(0,0,-1),travel_m=.015,dwell_s=2.1):
        point=vector3(point_world_m,4.);direction=np.asarray(direction,float)
        if direction.shape!=(3,) or not np.isfinite(direction).all() or np.linalg.norm(direction)<1e-8:
            raise ValueError('Invalid press direction')
        direction=direction/np.linalg.norm(direction)
        if not .001<=travel_m<=.05:raise ValueError('Invalid press travel')
        def execute():
            current=np.array(self.state()['hand_position_world_m'])
            self.push(self.hand_for_tool_point(point)-current,.06)
            self.push(direction*travel_m,.04)
            self.hold(dwell_s);return self.state()
        return self._log('press',{'target_world_m':point.tolist(),'direction':direction.tolist(),
                         'travel_m':travel_m,'dwell_s':dwell_s},execute)
