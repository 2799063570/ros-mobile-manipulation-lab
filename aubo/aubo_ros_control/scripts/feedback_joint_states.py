#!/usr/bin/env python3
"""Forward each controller sample with its original stamp to MoveIt and TF."""
import threading

import rospy
from sensor_msgs.msg import JointState


class FeedbackRelay:
    def __init__(self):
        self.defaults = rospy.get_param('~default_positions', {})
        self.lock = threading.Lock()
        self.publisher = rospy.Publisher('joint_states', JointState, queue_size=10)
        self.subscribers = [rospy.Subscriber(topic, JointState, self.forward, queue_size=10)
                            for topic in rospy.get_param('~source_list')]

    def forward(self, source):
        n = len(source.name)
        if not n or len(source.position) != n or any(len(v) not in (0, n) for v in (source.velocity, source.effort)):
            rospy.logwarn_throttle(5, 'Skipping malformed joint feedback')
            return
        with self.lock:
            # Supply the URDF rest position only for uninstrumented fingers.
            # Once observed, a finger is forwarded only on its own feedback.
            for name in source.name:
                self.defaults.pop(name, None)
            if not self.defaults:
                self.publisher.publish(source)
                return
            msg = JointState(header=source.header, name=list(source.name) + list(self.defaults),
                             position=list(source.position) + list(self.defaults.values()))
            if source.velocity:
                msg.velocity = list(source.velocity) + [0.] * len(self.defaults)
            if source.effort:
                msg.effort = list(source.effort) + [0.] * len(self.defaults)
            self.publisher.publish(msg)


if __name__ == '__main__':
    rospy.init_node('aubo_joint_state_relay')
    relay = FeedbackRelay()
    rospy.spin()
