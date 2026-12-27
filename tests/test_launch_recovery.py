"""Mocked service-response loss and staged startup tests (no ROS/hardware)."""
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock
from test_launch_scenario import extracted

ROOT = Path(__file__).resolve().parents[1]
AUTO = ROOT / 'src/rc_mini_v3/rc_mini_v3/auto_readiness.py'


class Future:
    def __init__(self, result=None, done=False):
        self.value, self.completed, self.cancelled = result, done, False

    def done(self):
        return self.completed

    def result(self):
        return self.value

    def cancel(self):
        self.cancelled = True


class Request:
    STARTUP = 0


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        ns = dict(math=math, time=NS(monotonic=lambda: self.now),
                  State=NS(PRIMARY_STATE_ACTIVE=3, PRIMARY_STATE_UNCONFIGURED=1),
                  GetState=NS(Request=Request), Trigger=NS(Request=Request),
                  ManageLifecycleNodes=NS(Request=Request))
        cls = extracted(AUTO, {'AutoReadiness'}, ns)['AutoReadiness']
        self.gate = g = cls.__new__(cls)
        g.states, g.pending, g.last_request, g.read_timeouts = {}, {}, {}, {}
        g.clients = {n: Mock() for n in g.LOCAL + g.NAV}
        g.manager_status = Mock()
        g.manager_start = Mock()
        g.manager_start.call_async.return_value = Future()
        g.stable_since = g.start_sent = g.start_future = g.start_reply = None
        g.manager_confirmed = False
        g.docked = Mock(return_value=True)
        g.node = Mock()

    def test_lost_read_retried_and_late_response_ignored(self):
        g = self.gate
        client = g.clients['amcl']
        first, second = Future(), Future(NS(current_state=NS(id=3)), True)
        client.call_async.side_effect = [first, second]
        self.assertFalse(g.lifecycle(('amcl',)))
        self.now = 0.8
        self.assertFalse(g.lifecycle(('amcl',)))
        self.assertEqual(client.call_async.call_count, 1)
        self.now = 1.1
        self.assertFalse(g.lifecycle(('amcl',)))
        self.assertTrue(first.cancelled)
        client.remove_pending_request.assert_called_once_with(first)
        first.completed = True
        first.value = NS(current_state=NS(id=1))
        self.now = 1.2
        self.assertTrue(g.lifecycle(('amcl',)))
        self.assertEqual(g.states['amcl'], (3, 1.1))
        self.assertEqual(g.read_timeouts['amcl'], 1)

    def test_cached_active_expires_despite_retries(self):
        g = self.gate
        g.states['amcl'] = (3, 0.)
        g.clients['amcl'].call_async.side_effect = [Future(), Future(), Future()]
        self.assertTrue(g.lifecycle(('amcl',)))
        self.now = 1.1
        self.assertTrue(g.lifecycle(('amcl',)))
        self.now = 2.2
        self.assertFalse(g.lifecycle(('amcl',)))

    def test_late_completed_reply_does_not_refresh_state(self):
        g = self.gate
        f = Future(NS(current_state=NS(id=3)), True)
        g.pending['amcl'] = (f, 0.)
        g.clients['amcl'].call_async.return_value = Future()
        self.now = 1.5
        self.assertFalse(g.lifecycle(('amcl',)))
        self.assertNotIn('amcl', g.states)

    def snapshot(self, nav, manager):
        g = self.gate
        g.states.update({n: (3, self.now) for n in g.LOCAL})
        g.states.update({n: (nav, self.now) for n in g.NAV})
        g.states[g.MANAGER] = (manager, self.now)
        g._poll_read = Mock()

    def test_startup_waits_for_all_and_settle_then_sends_once(self):
        g = self.gate
        self.snapshot(1, False)
        g.states.pop('controller_server')
        self.assertFalse(g.nav_startup_ready())
        g.manager_start.call_async.assert_not_called()
        self.snapshot(1, False)
        self.assertFalse(g.nav_startup_ready())
        self.now = 1.
        self.snapshot(1, False)
        self.assertFalse(g.nav_startup_ready())
        self.now = 2.1
        self.snapshot(1, False)
        self.assertFalse(g.nav_startup_ready())
        g.manager_start.call_async.assert_called_once()
        self.assertEqual(g.manager_start.call_async.call_args.args[0].command, Request.STARTUP)
        # Lost STARTUP response: partial active is not enough; manager confirms once all active.
        self.now = 3.
        self.snapshot(2, False)
        self.assertFalse(g.nav_startup_ready())
        self.snapshot(3, False)
        self.assertFalse(g.nav_startup_ready())
        self.snapshot(3, True)
        self.assertTrue(g.nav_startup_ready())
        g.manager_start.call_async.assert_called_once()

    def test_explicit_startup_failure_not_replayed_or_authorized(self):
        g = self.gate
        g.start_sent = 0.
        g.start_future = Future(NS(success=False), True)
        self.now = 5.
        self.snapshot(3, True)
        self.assertFalse(g.nav_startup_ready())
        self.assertEqual(g.start_reply, 'failed')
        g.manager_start.call_async.assert_not_called()

    def test_stale_manager_confirmation_cannot_release(self):
        g = self.gate
        self.now = 2.
        g.start_sent = 1.
        self.snapshot(3, True)
        g.states[g.MANAGER] = (True, 0.5)
        self.assertFalse(g.nav_startup_ready())

    def test_manual_nav2_default_unchanged(self):
        wrapper = ROOT / 'src/dependencies/turtlebot4/turtlebot4_navigation/launch/nav2.launch.py'
        launch = ROOT / 'src/rc_bringup/launch/system.launch.py'
        self.assertIn("DeclareLaunchArgument('autostart', default_value='true'", wrapper.read_text())
        self.assertIn("('autostart', LaunchConfiguration('autostart'))", wrapper.read_text())
        self.assertIn("use_sim_time='false', autostart='false'", launch.read_text())


if __name__ == '__main__':
    unittest.main()
