"""Integration TODO: sole Nav2 candidate gate (intentionally unavailable).

Validate mission_id + motion_id, lease and receipt age; clear candidate data
at each new goal, reject pre-epoch stamps and block on STOP/lease/safety failure.
Collision monitoring + independent robot-side command timeout are required.
No /cmd_vel publisher is created by this scaffold.
"""

def main():
    raise SystemExit('Velocity gate not implemented; motion disabled')
