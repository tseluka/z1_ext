#!/usr/bin/env python3
"""Rail response check against a running z1_rail.launch (needs nothing else running on the rail).
Holds 0, steps to 0.3 m (shows the force/speed caps), then a 0.2 m/s / 0.5 m/s^2 profile to -0.3 m.
Run: rosrun z1_ext_gazebo rail_step_test.py"""
import rospy, time
from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
q={}
def cb(m):
    if 'rail_joint' in m.name:
        i=m.name.index('rail_joint'); q['p']=m.position[i]; q['v']=m.velocity[i]; q['e']=m.effort[i]
rospy.init_node('rail_test')
rospy.Subscriber('/z1_gazebo/joint_states',JointState,cb)
pub=rospy.Publisher('/z1_gazebo/rail_controller/command',Float64,queue_size=1)
while 'p' not in q and not rospy.is_shutdown(): rospy.sleep(0.1)
print('start',q)
pub.publish(0.0); rospy.sleep(2.0); print('hold at 0',q)
# raw step 0 -> 0.3 (no profile): shows force/velocity caps
t0=rospy.get_time(); pub.publish(0.3); vmax=0; emax=0; t90=None
while rospy.get_time()-t0<4:
    vmax=max(vmax,abs(q['v'])); emax=max(emax,abs(q['e']))
    if t90 is None and q['p']>=0.27: t90=rospy.get_time()-t0
    rospy.sleep(0.002)
print('step 0.3: t90=%s vmax=%.3f emax=%.1f final=%.4f'%(t90,vmax,emax,q['p']))
# profiled move 0.3 -> -0.3 at 0.2 m/s, 0.5 m/s^2, track error
x=0.3; v=0; a=0.5; vm=0.2; lag=0; dt=0.01; t0=rospy.get_time()
while x>-0.3:
    d=x+0.3; v=min(vm, v+a*dt, (2*a*d)**0.5); x=max(-0.3,x-v*dt); pub.publish(x)
    lag=max(lag,abs(q['p']-x)); rospy.sleep(dt)
rospy.sleep(1.0); print('profile move: %.2fs max lag %.1f mm final %.4f'%(rospy.get_time()-t0,lag*1000,q['p']))
