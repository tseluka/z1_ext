#!/usr/bin/env python3
"""Tipping test for the free-standing slider (z1_slider.launch anchored:=false sim_ctrl:=false).

Drives the arm joints directly (unitree MotorCmd, no sim_ctrl), ramps into each pose, holds it,
optionally runs the carriage end to end, and reports the end-effector reach and how far the
slider base tilts / slides. A tilt of more than ~1 deg means a foot board has lifted.
"""
import math
import sys
import rospy
from std_msgs.msg import Float64
from unitree_legged_msgs.msg import MotorCmd
from gazebo_msgs.srv import GetLinkState

PMSM = 10
KP = [300, 600, 300, 200, 150, 100]
KD = [15, 30, 15, 10, 8, 5]
POSES = {  # joint1..6 (rad)
    'folded':          [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    'reach_forward_x': [0.0, 1.5, -0.6, -0.9, 0.0, 0.0],
    'reach_side_y':    [math.pi / 2, 1.5, -0.6, -0.9, 0.0, 0.0],
    'reach_side_low':  [math.pi / 2, 2.0, -0.9, -0.6, 0.0, 0.0],
}

rospy.init_node('slider_tip_test')
pubs = [rospy.Publisher('/z1_gazebo/Joint0%d_controller/command' % (i + 1), MotorCmd, queue_size=1)
        for i in range(6)]
rail = rospy.Publisher('/z1_gazebo/rail_controller/command', Float64, queue_size=1)
rospy.wait_for_service('/gazebo/get_link_state')
link_state = rospy.ServiceProxy('/gazebo/get_link_state', GetLinkState)
q_now = [0.0] * 6


def send(q):
    for i, p in enumerate(pubs):
        p.publish(MotorCmd(mode=PMSM, q=q[i], dq=0.0, tau=0.0, Kp=KP[i], Kd=KD[i]))


def ramp(q_goal, secs=3.0):
    global q_now
    r = rospy.Rate(200)
    n = int(secs * 200)
    q0 = list(q_now)
    for k in range(1, n + 1):
        s = 0.5 - 0.5 * math.cos(math.pi * k / n)
        send([a + (b - a) * s for a, b in zip(q0, q_goal)])
        r.sleep()
    q_now = list(q_goal)


def hold(secs):
    t_end = rospy.Time.now() + rospy.Duration(secs)
    worst = 0.0
    while rospy.Time.now() < t_end and not rospy.is_shutdown():
        send(q_now)
        worst = max(worst, tilt_deg()[0])
        rospy.sleep(0.01)
    return worst


def pose_of(link):
    return link_state(link, 'world').link_state.pose


def tilt_deg():
    p = pose_of('z1_gazebo::slider_base')
    o = p.orientation
    # angle between the base's z axis and world z
    zz = 1 - 2 * (o.x ** 2 + o.y ** 2)
    return math.degrees(math.acos(max(-1.0, min(1.0, zz)))), p.position


def ee_reach():
    b = pose_of('z1_gazebo::carriage').position
    e = pose_of('z1_gazebo::link06').position
    return math.hypot(e.x - b.x, e.y - b.y), e.z


rospy.sleep(1.0)
rail.publish(Float64(0.0))
results = []
for name in ['folded', 'reach_forward_x', 'reach_side_y', 'reach_side_low']:
    ramp(POSES[name])
    worst = hold(2.0)
    t, pos = tilt_deg()
    reach, z = ee_reach()
    results.append((name, 'static', reach, z, worst, pos))
    print('%-16s static : reach %.3f m (z %.3f)  max tilt %.2f deg  base at (%.4f, %.4f)'
          % (name, reach, z, worst, pos.x, pos.y))
    sys.stdout.flush()
    if name in ('reach_forward_x', 'reach_side_y'):
        worst = 0.0
        for target in (0.37, -0.37, 0.0):
            rail.publish(Float64(target))
            worst = max(worst, hold(3.0))
        t, pos = tilt_deg()
        print('%-16s + rail end-to-end (step commands, 63 N): max tilt %.2f deg  base at (%.4f, %.4f)'
              % (name, worst, pos.x, pos.y))
        sys.stdout.flush()
ramp(POSES['folded'])
