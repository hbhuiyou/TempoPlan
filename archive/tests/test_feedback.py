import unittest
from feedback.bridge import allowed_views
from feedback.control import validate


class FeedbackConditions(unittest.TestCase):
    def test_condition_camera_availability(self):
        self.assertEqual(allowed_views('fixed',False),['top','main'])
        self.assertEqual(allowed_views('all',True),['top','main','wrist'])
        self.assertEqual(allowed_views('adaptive',False),['top','main'])
        self.assertEqual(allowed_views('adaptive',True),['top','main','wrist'])

    def state(self,mode='fixed',enabled=False):
        return dict(mode=mode,wrist_enabled=enabled,views=allowed_views(mode,enabled),
                    measurement_id='obs',decisions=1,coarse_done=True,gripper_closed=False)

    def decision(self,state,action='move'):
        return dict(measurement_id='obs',inspected_views=state['views'],visual_reason='Actual review',
                    action=action,xyz_m=[0,0,-.02])

    def test_handoff_only_adaptive_after_coarse(self):
        for mode in ['fixed','all']:
            state=self.state(mode,mode=='all')
            with self.assertRaises(ValueError):validate(state,self.decision(state,'enable_wrist'))
        state=self.state('adaptive')
        validate(state,self.decision(state,'enable_wrist'))
        state['coarse_done']=False
        with self.assertRaises(ValueError):validate(state,self.decision(state,'enable_wrist'))

    def test_fresh_images_and_all_condition_views_required(self):
        state=self.state('all',True)
        decision=self.decision(state)
        validate(state,decision)
        decision['inspected_views']=['top','main']
        with self.assertRaises(ValueError):validate(state,decision)
        state['measurement_id']=None
        with self.assertRaises(ValueError):validate(state,decision)

    def test_no_retries_and_shared_motion_limits(self):
        for mode in ['fixed','all','adaptive']:
            state=self.state(mode,mode=='all')
            decision=self.decision(state)
            decision['xyz_m']=[.007,0,0]
            with self.assertRaises(ValueError):validate(state,decision)
            state['gripper_closed']=True
            with self.assertRaises(ValueError):validate(state,self.decision(state,'close'))


if __name__=='__main__':unittest.main()
