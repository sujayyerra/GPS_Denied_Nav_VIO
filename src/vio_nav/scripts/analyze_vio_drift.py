#!/usr/bin/env python3
import argparse
import glob
import os

import numpy as np
import pandas as pd
from pyulog import ULog
import matplotlib.pyplot as plt

DEFAULT_LOG_GLOB = os.path.expanduser(
    '~/Documents/PX4-Autopilot/build/px4_sitl_default/rootfs/log/*/*.ulg')
DEFAULT_OUT = os.path.expanduser('~/vio_nav_ws/results/vio_logs/vio_drift_analysis.png')


def find_latest_log():
    files = glob.glob(DEFAULT_LOG_GLOB)
    if not files:
        raise SystemExit(f'No .ulg files found under {DEFAULT_LOG_GLOB}')
    return max(files, key=os.path.getmtime)


def dataset_df(ulog, name):
    d = ulog.get_dataset(name)
    return pd.DataFrame(d.data)


def gps_denied_window(ulog):
    # Detected from EKF2_GPS_CTRL param_set events, NOT vehicle_gps_position
    # fix_type: gps_kill_node only toggles EKF2's GPS fusion bitmask, it
    # never touches SIM_GPS_USED, so the simulated GPS receiver's fix_type
    # stays valid (3) the whole flight. fix_type would silently show an
    # empty/wrong denied window here.
    events = [(t, v) for (t, n, v) in ulog.changed_parameters if n == 'EKF2_GPS_CTRL']
    kill_t = next((t for t, v in events if v == 0), None)
    restore_t = next((t for t, v in events if v != 0 and kill_t and t > kill_t), None)
    return kill_t, restore_t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log', nargs='?', default=None, help='.ulg path (default: latest SITL log)')
    ap.add_argument('--out', default=DEFAULT_OUT)
    args = ap.parse_args()

    log_path = args.log or find_latest_log()
    print(f'Analyzing {log_path}')
    ulog = ULog(log_path)

    est = dataset_df(ulog, 'vehicle_local_position')
    gt = dataset_df(ulog, 'vehicle_local_position_groundtruth')
    kill_t, restore_t = gps_denied_window(ulog)

    gt_x = np.interp(est['timestamp'], gt['timestamp'], gt['x'])
    gt_y = np.interp(est['timestamp'], gt['timestamp'], gt['y'])
    drift = np.hypot(est['x'] - gt_x, est['y'] - gt_y)
    t0 = est['timestamp'].iloc[0]
    t_s = (est['timestamp'] - t0) * 1e-6

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))

    ax1.plot(est['y'], est['x'], color='#0ea5e9', label='EKF2 estimate')
    ax1.plot(gt_y, gt_x, '--', color='#10b981', alpha=0.7, label='groundtruth')
    ax1.set_xlabel('East (m)')
    ax1.set_ylabel('North (m)')
    ax1.set_aspect('equal')
    ax1.set_title('Trajectory (top-down)')
    ax1.legend()

    ax2.plot(t_s, drift, color='#0ea5e9', label='horizontal drift (m)')
    if kill_t is not None:
        end_t = restore_t if restore_t is not None else est['timestamp'].iloc[-1]
        ax2.axvspan((kill_t - t0) * 1e-6, (end_t - t0) * 1e-6,
                    color='#ef4444', alpha=0.15, label='GPS-denied (EKF2_GPS_CTRL=0)')
    ax2.set_xlabel('time (s)')
    ax2.set_ylabel('drift vs groundtruth (m)')
    ax2.set_title('Horizontal drift vs time')
    ax2.legend()

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    fig.tight_layout()
    fig.savefig(args.out, dpi=150)
    print(f'Saved {args.out}')

    if kill_t is not None:
        end_t = restore_t if restore_t is not None else est['timestamp'].iloc[-1]
        mask = (est['timestamp'] >= kill_t) & (est['timestamp'] <= end_t)
        duration_min = (end_t - kill_t) / 1e6 / 60
        max_drift = drift[mask].max()
        print(f'GPS-denied duration: {(end_t - kill_t) / 1e6:.1f}s')
        print(f'Max drift: {max_drift:.2f}m')
        print(f'Mean drift: {drift[mask].mean():.2f}m')
        if duration_min > 0:
            print(f'Drift rate: {max_drift / duration_min:.2f} m/min')
    else:
        print('No EKF2_GPS_CTRL=0 param_set event found in this log -- '
              'GPS was never killed during this flight.')


if __name__ == '__main__':
    main()
