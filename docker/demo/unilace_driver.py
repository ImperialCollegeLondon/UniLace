#!/usr/bin/env python3
"""Headless drivers for the UniLace prebuilt scenes (used by run_demo.sh).

demo : the README "Demo" scene (scripted aglet insertion through all eyelets) with the upstream
       ROS wrapper (param server + ROS-TCP endpoint); waits for the scene's "Finished" /
       "Branch lengths" log lines (Unity pauses but never quits on its own).
gym  : the UniLaceGym scene through the upstream gymnasium wrapper (uni_lace_gym_simple_policy.py
       without the interactive input()/plt.show()): one step() to the "observe" pose, save the RGB-D
       observations to a PNG, one reset(), close().
"""
import os
import re
import sys
import time
import subprocess

import numpy as np
import yaml

np.float = np.float64

LOG_DIR = os.environ.get('UNITY_LOG_DIR', '/tmp/unity_logs')
OUT_DIR = os.environ.get('DEMO_OUT', '/tmp/demo_out')
TIMEOUT = float(os.environ.get('DEMO_TIMEOUT', '600'))
BUILD = '/UniLace/UniLace/Build'


def tail_until(log, patterns, timeout, proc=None):
    """Follow a Unity log until one of the regexes matches; return (pattern, line) or (None, None)."""
    t0 = time.time()
    pos = 0
    while time.time() - t0 < timeout:
        if os.path.exists(log):
            with open(log, errors='replace') as f:
                f.seek(pos)
                chunk = f.read()
                pos = f.tell()
            for line in chunk.splitlines():
                if line.strip() and not line.startswith(('UnityEngine', '(Filename')):
                    print('[unity] ' + line.rstrip(), flush=True)
                for p in patterns:
                    if re.search(p, line):
                        return p, line
        if proc is not None and proc.poll() is not None:
            print('[driver] Unity exited with code %s' % proc.returncode, flush=True)
            return None, None
        time.sleep(1)
    return None, None


def screen_status():
    """OCR of the on-screen status panel (top-right) of the Unity window on the Xvfb display.
    The scene scripts' Debug.Log lines (e.g. "Finished", "Branch lengths") never reach the player log in
    this headless setup, so the status text drawn by FpsDisplay is the observable outcome."""
    cmd = ('import -display "$DISPLAY" -window root png:- | convert png:- -crop 360x70+280+0 +repage '
           '-colorspace Gray -threshold 90%% -negate -resize 300%% %s/status.png && '
           'tesseract %s/status.png - --psm 6 2>/dev/null') % (OUT_DIR, OUT_DIR)
    try:
        txt = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=30).stdout
    except subprocess.TimeoutExpired:
        return ''
    return ' '.join(txt.split())


def classify(txt):
    if re.search(r'Status:?\s*S\w{2,4}ess', txt):
        return 'success'
    if re.search(r'ailed|Fail', txt):
        return 'failed'
    return None


def run_demo():
    """README "make demo": Demo scene with the upstream ROS wrapper and param_demo.yaml (unchanged).
    The scripted aglet motion does not always finish: in some episodes an aglet stops short of a waypoint and
    the scene's 180 s "no motion" watchdog fires ("Status: Failed"). Each attempt restarts the player (new
    random initial state); up to DEMO_ATTEMPTS attempts, each up to DEMO_TIMEOUT s."""
    import rospy
    from uni_lace_msgs.srv import UniLaceInfoService
    from uni_lace.uni_lace_ros_wrapper import UniLaceRosWrapper
    os.makedirs(OUT_DIR, exist_ok=True)
    with open('/UniLace/user_gym_policy/param_demo.yaml') as f:
        params = yaml.load(f, Loader=yaml.FullLoader)
    ros_wrapper = UniLaceRosWrapper(params, debug=False)
    print('[UniLaceDemo] ROS Wrapper ready', flush=True)
    attempts = int(os.environ.get('DEMO_ATTEMPTS', '3'))
    timeout = float(os.environ.get('DEMO_TIMEOUT', '240'))
    ok = False
    for attempt in range(1, attempts + 1):
        t0 = time.time()
        proc = subprocess.Popen([BUILD + '/Demo.x86_64'], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
        print('[demo] attempt %d/%d: Unity Demo scene started' % (attempt, attempts), flush=True)
        status, txt = None, ''
        while time.time() - t0 < timeout and proc.poll() is None:
            time.sleep(10)
            txt = screen_status()
            status = classify(txt)
            print('[demo] t=%4.0fs screen status (OCR): %s' % (time.time() - t0, txt[:60]), flush=True)
            if status:
                break
        shot = '%s/demo_attempt%d_screen.xwd' % (OUT_DIR, attempt)
        subprocess.call('xwd -root -display "$DISPLAY" -silent > %s' % shot, shell=True)
        if status == 'success':
            ok = True
            info = rospy.ServiceProxy('unity_metric_info', UniLaceInfoService)().info.data
            print('[demo] attempt %d: Demo scene laced all %d eyelets in <= %.0f s wall clock (10 s polling)'
                  % (attempt, params['num_eyelets'], time.time() - t0), flush=True)
            print('[demo] unity_metric_info: %s' % info, flush=True)
        else:
            print('[demo] attempt %d: no success (%s) after %.0f s' % (attempt, status or 'stalled/timeout',
                                                                    time.time() - t0), flush=True)
        print('[demo] screen saved to %s' % shot, flush=True)
        proc.terminate()
        subprocess.call(['pkill', '-f', 'Demo.real'])
        time.sleep(3)
        if ok:
            break
    ros_wrapper.shutdown()
    return ok


def run_gym():
    import cv2
    from uni_lace.uni_lace_gym_env import UniLaceGymEnv
    sys.path.insert(0, '/UniLace/user_gym_policy')
    # same actions as the upstream test policy (observe pose)
    test_action_l = [-0.720012903213501, -0.3579239249229431, 1.772327184677124, 0.13136780261993408,
                     -0.648350715637207, 1.1232486963272095, -1.8344221115112305]
    test_action_r = [0.8814099431037903, -0.36250463128089905, -1.85231351852417, -0.028060272336006165,
                     0.606028139591217, 1.1636393070220947, 1.9661468267440796]
    with open('/UniLace/user_gym_policy/param_gym.yaml') as f:
        params = yaml.load(f, Loader=yaml.FullLoader)
    t0 = time.time()
    env = UniLaceGymEnv(params=params)
    print('[gym] environment up in %.1f s' % (time.time() - t0), flush=True)
    t1 = time.time()
    obs, reward, done, info = env.step(test_action_l, test_action_r, 0, 1, 1, 1)
    print('[gym] step() took %.1f s' % (time.time() - t1), flush=True)
    print('[gym] obs keys: %s' % sorted(obs.keys()), flush=True)
    n_rgb = n_depth = 0
    tiles = []
    for img in obs['rgbd_images']:
        rgb, depth = img.get('rgb'), img.get('depth')
        desc = '%s: rgb=%s depth=%s' % (img.get('name', '?'), None if rgb is None else rgb.shape,
                                       None if depth is None else depth.shape)
        if depth is not None:
            valid = depth[np.isfinite(depth) & (depth > 0)]
            if valid.size:
                desc += ' depth[mm] min/med/max=%.0f/%.0f/%.0f' % (valid.min(), np.median(valid), valid.max())
        if rgb is not None:
            desc += ' rgb mean=%.1f std=%.1f' % (rgb.mean(), rgb.std())
            n_rgb += 1
        if depth is not None:
            n_depth += 1
        print('[gym]   ' + desc, flush=True)
        top = cv2.resize(cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2BGR), (640, 360)) if rgb is not None else np.zeros((360, 640, 3), np.uint8)
        if depth is not None:
            d = cv2.normalize(cv2.resize(depth, (640, 360)), None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
            bot = cv2.cvtColor(d, cv2.COLOR_GRAY2BGR)
        else:
            bot = np.zeros((360, 640, 3), np.uint8)
        tiles.append(np.vstack([top, bot]))
    for k, v in obs.items():
        if k != 'rgbd_images':
            print('[gym]   %s = %s' % (k, str(v)[:400]), flush=True)
    os.makedirs(OUT_DIR, exist_ok=True)
    if tiles:
        cv2.imwrite(os.path.join(OUT_DIR, 'gym_obs.png'), np.hstack(tiles))
        print('[gym] observations saved to %s/gym_obs.png' % OUT_DIR, flush=True)
    t2 = time.time()
    env.reset()
    print('[gym] reset() took %.1f s' % (time.time() - t2), flush=True)
    print('[gym] ground_truth eyelet_to_be_laced = %s' % env._get_info().get('eyelet_to_be_laced'), flush=True)
    env.unity_process.terminate()
    return n_rgb > 0 and n_depth > 0


if __name__ == '__main__':
    mode = sys.argv[1] if len(sys.argv) > 1 else 'demo'
    os.makedirs('/tmp/demo_cwd', exist_ok=True)
    os.chdir('/tmp/demo_cwd')  # the ROS wrapper writes redirect.out in the cwd
    ok = {'demo': run_demo, 'gym': run_gym}[mode]()
    print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'), flush=True)
    os._exit(0 if ok else 1)
