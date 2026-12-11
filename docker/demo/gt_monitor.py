#!/usr/bin/env python3
"""Subscribe to UniLaceLive's /groundtruth (JSON string published by GroundTruthManagerROS) and keep a summary
in <out>/gt_status.json: whether the scene's judge ever set success=true (all eyelets laced and both aglets
pulled away from the shoe), when, and the latest eyelet_to_be_laced list."""
import json
import sys
import time
import rospy
from std_msgs.msg import String

out = sys.argv[1]
state = {'msgs': 0, 'success': False, 'success_time': None, 'eyelet_to_be_laced': None, 't0': time.time()}


def cb(msg):
    try:
        gt = json.loads(msg.data)
    except ValueError:
        return
    state['msgs'] += 1
    state['eyelet_to_be_laced'] = gt.get('eyelet_to_be_laced')
    if gt.get('success') and not state['success']:
        state['success'] = True
        state['success_time'] = round(time.time() - state['t0'], 1)
        print('[gt] scene judge: success at t=%.0fs' % state['success_time'], flush=True)
    with open(out, 'w') as f:
        json.dump(state, f)


rospy.init_node('gt_monitor', anonymous=True)
rospy.Subscriber('/groundtruth', String, cb, queue_size=1)
rospy.spin()
