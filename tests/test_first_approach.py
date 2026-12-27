"""Offline geometry, planner and moving-target tests (no ROS or motion)."""
import math
from pathlib import Path
from types import SimpleNamespace as NS
import time
import unittest
from unittest.mock import Mock
from test_launch_scenario import extracted

P = Path(__file__).resolve().parents[1] / 'src/rc_mini_v3/rc_mini_v3/first_approach.py'
names = {'Grid','finite_xy','candidates','valid_goal','segment_distance','valid_path','WebcamApproach','PlannerProbe'}
env = extracted(P, names, dict(math=math, time=time))
Grid, candidates, valid_goal, valid_path = (env[n] for n in ('Grid','candidates','valid_goal','valid_path'))
Gate = env['WebcamApproach']
Probe = env['PlannerProbe']

def grid(blocked=(), yaw=0.):
    data = [0]*10000
    for x,y,c in blocked:
        data[y*100+x] = c
    return Grid(NS(data=data, info=NS(resolution=.1,width=100,height=100,
               origin=NS(position=NS(x=0.,y=0.),orientation=NS(w=math.cos(yaw/2),x=0.,y=0.,z=math.sin(yaw/2))))))

class GeometryTests(unittest.TestCase):
    def test_fixed_radius_and_order(self):
        car=(5.,5.)
        goals=candidates((2.,5.),car,.9,[],.65)
        self.assertEqual(len(goals),12)
        self.assertAlmostEqual(goals[0][0],4.1)
        for g in goals:
            self.assertAlmostEqual(math.dist(g[:2],car),.9)
            self.assertAlmostEqual(math.cos(g[2]),(car[0]-g[0])/.9)
        self.assertEqual(candidates((2.,5.),car,.9,[car],1.), [])

    def test_wall_between_goal_and_target(self):
        g=grid([(45,y,100) for y in range(100)])
        self.assertFalse(valid_goal(g,(4.1,5.,0.),(5.,5.),[],.65,.21))
        self.assertTrue(valid_goal(g,(5.9,5.,math.pi),(5.,5.),[],.65,.21))

    def test_footprint_and_unknown_and_bounds(self):
        self.assertFalse(grid([(42,50,100)]).disk_clear((4.05,5.05),.21))
        self.assertFalse(grid([(40,50,-1)]).disk_clear((4.05,5.05),.21))
        self.assertFalse(grid().disk_clear((.05,.05),.21))
        self.assertFalse(grid([(40,50,99)]).disk_clear((4.05,5.05),.21))
        self.assertTrue(grid([(42,50,70)]).disk_clear((4.05,5.05),.21))

    def test_inflation_is_not_wall_but_corner_is_checked(self):
        self.assertTrue(grid([(45,50,70)]).line_clear((4.05,5.05),(5.05,5.05)))
        self.assertFalse(grid([(41,40,100)]).line_clear((4.05,4.05),(4.25,4.25)))
        self.assertFalse(grid([(45,50,-1)]).line_clear((4.05,5.05),(5.05,5.05)))

    def test_rotated_map(self):
        g=grid([(40,50,100)],math.pi/2)
        self.assertFalse(g.disk_clear((-5.05,4.05),.21))

    def test_path_endpoint_and_collision(self):
        g=grid(); goal=(4.1,5.,0.); car=(5.,5.); robot=(2.,5.)
        good=[robot,(3.,5.),goal[:2]]
        args=(goal,car,[],.65,.21,.10,robot)
        self.assertTrue(valid_path(g,good,*args))
        self.assertFalse(valid_path(g,[robot,(3.8,5.)],*args))
        self.assertFalse(valid_path(g,[goal[:2]],*args))
        self.assertFalse(valid_path(g,[],*args))
        self.assertFalse(valid_path(grid([(30,50,100)]),good,*args))
        self.assertFalse(valid_path(g,[robot,(5.,5.),goal[:2]],*args))
        self.assertFalse(valid_path(g,good,goal,car,[(3.,5.)],.65,.21,.1,robot))

class GateTests(unittest.TestCase):
    def make_gate(self):
        a=Gate.__new__(Gate)
        a.node=NS(dummy_clearance_m=.65,goal_update_min_m=.3,stop_distance_m=.9,
                  goal_update_period_sec=.5,navigator=NS(getPoseStamped=lambda p,y:p))
        a.footprint=.21; a.end_tol=.1; a.timeout=2.; a.max_age=2.5
        a.probe=Mock(busy=False)
        a.probe.poll.return_value=(False,None)
        a.probe.start.return_value=True
        a.snapshot=(grid(),10.,time.monotonic())
        a.target=a.pending=a.approved=a.approved_target=None
        a.queue=[]; a.retry_at=0.
        return a

    def test_costmap_stale_and_invalid(self):
        a=self.make_gate()
        self.assertIsNone(a.grid(13.))
        self.assertIsNone(a.select(13.,(2.,5.),(5.,5.),[]))
        a.probe.start.assert_not_called()

    def test_success_and_retain_then_moved_or_blocked(self):
        a=self.make_gate(); robot=(2.,5.); car=(5.,5.)
        self.assertIsNone(a.select(10.,robot,car,[]))
        goal=a.pending
        a.probe.poll.return_value=(True,[robot,goal[:2]])
        self.assertEqual(a.select(10.1,robot,car,[]),goal)
        self.assertTrue(a.retain(10.1,goal,car,[],.3))
        self.assertFalse(a.retain(10.1,goal,(5.31,5.),[],.3))
        a.snapshot=(grid([(45,y,100) for y in range(100)]),10.,time.monotonic())
        self.assertFalse(a.retain(10.1,goal,car,[],.3))

    def test_failed_path_tries_next_candidate(self):
        a=self.make_gate(); robot=(2.,5.); car=(5.,5.)
        a.select(10.,robot,car,[])
        first=a.pending
        a.probe.poll.return_value=(True,None)
        self.assertIsNone(a.select(10.1,robot,car,[]))
        self.assertIsNotNone(a.pending)
        self.assertNotEqual(first,a.pending)

    def test_moving_target_discards_old_result(self):
        a=self.make_gate(); robot=(2.,5.); car=(5.,5.)
        a.select(10.,robot,car,[])
        old=a.pending
        a.probe.poll.return_value=(True,[robot,old[:2]])
        self.assertIsNone(a.select(10.1,robot,(5.4,5.),[]))
        self.assertIsNone(a.approved)
        a.probe.abort.assert_called()
        self.assertNotEqual(old,a.pending)

    def test_all_candidates_blocked_no_request(self):
        a=self.make_gate()
        a.snapshot=(grid([(x,y,100) for x in range(39,62) for y in range(39,62)]),10.,time.monotonic())
        self.assertIsNone(a.select(10.,(2.,5.),(5.,5.),[]))
        a.probe.start.assert_not_called()

    def test_no_concurrent_probe_while_old_request_drains(self):
        a=self.make_gate()
        a.probe.busy=True
        self.assertIsNone(a.select(10.,(2.,5.),(5.,5.),[]))
        a.probe.start.assert_not_called()

class ProbeTests(unittest.TestCase):
    def test_timeout_discards_and_cancels_late_accepted_goal(self):
        env['GoalStatus']=NS(STATUS_SUCCEEDED=4)
        p=Probe.__new__(Probe)
        p.send=Mock(); p.send.done.return_value=True
        p.handle=p.result=None
        p.deadline=time.monotonic()-1
        p.discard=p.cancel_sent=p.faulted=False
        handle=p.send.result.return_value
        handle.accepted=True
        result=handle.get_result_async.return_value
        result.done.return_value=False
        self.assertEqual(p.poll(),(False,None))
        handle.cancel_goal_async.assert_called_once()
        self.assertTrue(p.busy)
        result.done.return_value=True
        result.result.return_value=NS(status=4,result=NS(error_code=0,path=NS(header=NS(frame_id='map'),poses=[])))
        self.assertEqual(p.poll(),(True,None))
        self.assertFalse(p.busy)

class FollowerTests(unittest.TestCase):
    def make_node(self, oakd=None, selected=None, old_goal=None):
        n=NS(align_busy=False,last_goal=old_goal,goal_finished=False,
             oakd=oakd,lost_timeout_sec=1.2,search_state=None,
             approach_established=old_goal is not None,
             stop_distance_m=.9,resume_margin_m=0.,dummy_clearance_m=.65,
             holding=False,goal_update_min_m=.3,goal_update_period_sec=.5,
             last_send_sec=0.,robot_pose=lambda:(2.,5.,0.),
             car_xy=lambda now:(5.,5.),active_dummies=lambda now:[],
             get_logger=Mock(),navigator=Mock(),webcam_approach=Mock())
        n.navigator.isTaskComplete.return_value=True
        n.navigator.getResult.return_value='SUCCEEDED'
        n.webcam_approach.retain.return_value=False
        n.webcam_approach.select.return_value=selected
        n.last_oakd_px=None
        n.align_done_sec=10.
        return n

    def run_approach(self,n):
        import sys
        sys.path.insert(0,str(P.parents[1]))
        from rc_mini_v3.helpers import approach_step,goal_changed
        f=extracted(P.with_name('rc_follower_node.py'),{'approach'},
                    dict(math=math,approach_step=approach_step,goal_changed=goal_changed,
                         TaskResult=NS(FAILED='FAILED')), 'RcFollower')['approach']
        f(n,10.)

    def test_webcam_pending_never_sends_goal(self):
        n=self.make_node()
        self.run_approach(n)
        n.webcam_approach.select.assert_called_once()
        n.navigator.goToPose.assert_not_called()

    def test_webcam_approved_sends_goal(self):
        n=self.make_node(selected=(4.1,5.,0.))
        self.run_approach(n)
        n.navigator.goToPose.assert_called_once()
        self.assertTrue(n.approach_established)

    def test_oakd_does_not_use_new_webcam_selector(self):
        n=self.make_node(oakd=((5.,5.),9.9))
        self.run_approach(n)
        n.webcam_approach.reset.assert_called_once()
        n.webcam_approach.select.assert_not_called()
        n.navigator.goToPose.assert_called_once()

    def test_invalid_existing_goal_cancelled_before_replan(self):
        n=self.make_node(old_goal=(4.1,5.,0.))
        n.navigator.isTaskComplete.return_value=False
        self.run_approach(n)
        n.navigator.cancelTask.assert_called()
        n.navigator.goToPose.assert_not_called()
        self.assertIsNone(n.last_goal)

if __name__ == '__main__':
    unittest.main()
