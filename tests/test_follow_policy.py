import sys, unittest
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/rc_control'))
sys.path.insert(0,str(ROOT/'src/rc_navigation'))
from rc_control.follow_policy import FollowPolicy, Observation
from rc_navigation.approach_goal import follow_candidate

class TestFollow(unittest.TestCase):
    def setUp(self):
        self.p=FollowPolicy()
    def obs(self,s,xy,t,now=None):
        return self.p.observe(s,Observation(xy,t,.9),t if now is None else now)
    def step(self,t,xy=(0.,0.),**kw):
        args=dict(started=True,global_done=False,task_idle=True,stopped=True,safety_ok=True,nav_failed=False)
        args.update(kw)
        return self.p.step(t,xy,**args)
    def enter(self):
        self.obs('webcam',(3.,0.),10.)
        self.assertEqual(self.step(10.).kind,'GLOBAL')
        self.assertEqual(self.step(10.1,global_done=True,stopped=False).kind,'STOP')
        self.obs('oakd',(2.,0.),10.2)
        self.assertEqual(self.step(10.2,global_done=True).source,'oakd')
    def test_priority_and_hold(self):
        self.enter()
        self.obs('oakd',(.9,0.),10.3)
        self.assertEqual(self.step(10.3).kind,'STOP')
        self.obs('oakd',(1.2,0.),10.4)
        self.assertEqual(self.step(10.4).kind,'STOP')
        self.obs('oakd',(1.5,0.),11.3)
        self.assertEqual(self.step(11.3).kind,'FOLLOW')
    def test_loss_and_reacquire(self):
        self.enter()
        self.assertEqual(self.step(13.,task_idle=False,stopped=False).kind,'CANCEL')
        self.assertEqual(self.step(13.1).kind,'SEARCH_GOTO')
        self.assertEqual(self.step(13.2,task_idle=False,stopped=False).kind,'WAIT')
        self.assertEqual(self.step(13.3).kind,'SPIN')
        self.assertEqual(self.step(13.4,task_idle=False).kind,'WAIT')
        self.assertEqual(self.step(13.5).kind,'STOP')
        self.assertEqual(self.p.state,'WAIT_REACQUIRE')
        self.obs('webcam',(3.,0.),14.)
        self.assertEqual(self.step(14.).kind,'FOLLOW')
    def test_fallback_and_freshness(self):
        self.enter()
        self.assertFalse(self.obs('oakd',(5.,0.),10.1,11.))
        self.assertFalse(self.obs('oakd',(float('nan'),0.),11.))
        self.obs('webcam',(4.,0.),13.)
        self.assertEqual(self.step(13.).source,'webcam')
    def test_throttle_and_cancel(self):
        self.enter()
        self.obs('oakd',(2.5,0.),10.5)
        self.assertEqual(self.step(10.5).kind,'WAIT')
        self.obs('oakd',(3.,0.),11.3)
        self.assertEqual(self.step(11.3,task_idle=False).kind,'CANCEL')
        self.assertEqual(self.step(11.4).kind,'FOLLOW')
    def test_stop_fault(self):
        self.enter()
        self.assertEqual(self.step(11.,safety_ok=False).kind,'STOP')
        self.assertEqual(self.step(11.1).kind,'STOP')
    def test_no_start_or_external(self):
        self.obs('oakd',(2.,0.),10.)
        self.assertEqual(self.step(10.).kind,'WAIT')
        self.assertEqual(self.step(10.,started=False).kind,'STOP')
    def test_standoff(self):
        self.assertEqual(follow_candidate((0,0),(3,0)),(2.,0.,0.))
        with self.assertRaises(ValueError): follow_candidate((0,0),(.5,0))
