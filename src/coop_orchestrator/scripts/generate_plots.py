#!/usr/bin/env python3
"""
Generate quantitative result plots from simulation CSV telemetry logs.
Reads /tmp/arm_telemetry.csv and /tmp/rover_nav_telemetry.csv and saves PNGs.
"""
import argparse
import csv
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def load_csv(path):
    if not os.path.exists(path):
        print(f"File not found: {path}")
        return None
    with open(path, 'r') as f:
        reader = csv.DictReader(f)
        valid_rows = []
        for r in reader:
            if None in r or any(v is None or v.strip() == '' for v in r.values()):
                continue
            try:
                parsed = {k: float(v) for k, v in r.items()}
                valid_rows.append(parsed)
            except ValueError:
                continue
    if not valid_rows:
        print(f"Empty CSV: {path}")
        return None
    data = {k: np.array([r[k] for r in valid_rows]) for k in valid_rows[0].keys()}
    return data


def plot_arm(arm_data, out_dir):
    t = arm_data['time_s']

    # 1. Cartesian Tracking Plot
    fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
    for idx, (col, label) in enumerate([('x', 'X [m]'), ('y', 'Y [m]'), ('z', 'Z [m]')]):
        axes[idx].plot(t, arm_data[col + 'd'], '--', linewidth=1.8, label='Desired')
        axes[idx].plot(t, arm_data[col], '-', linewidth=1.5, label='Actual')
        axes[idx].set_ylabel(label)
        axes[idx].grid(True, alpha=0.3)
        axes[idx].legend(loc='upper right', fontsize=8)

    axes[3].plot(t, arm_data['pos_err'] * 1000.0, 'r-', linewidth=1.5)
    axes[3].set_ylabel('Error [mm]')
    axes[3].set_xlabel('Time [s]')
    axes[3].grid(True, alpha=0.3)
    fig.suptitle('Arm Operational-Space Cartesian Trajectory Tracking (Effort Control)', fontsize=13)
    plt.tight_layout()
    p1 = os.path.join(out_dir, 'arm_cartesian_tracking.png')
    plt.savefig(p1, dpi=180)
    plt.close(fig)
    print(f"Saved {p1}")

    # 2. Joint Efforts Plot
    fig, ax = plt.subplots(figsize=(10, 4.8))
    for i in range(4):
        ax.plot(t, arm_data[f'tau{i}'], linewidth=1.4, label=f'tau_{i} (j{i})')
    ax.set_title('Manipulator Joint Effort Commands (Operational-Space + Gravity Compensation)')
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Torque [Nm]')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='upper right')
    plt.tight_layout()
    p2 = os.path.join(out_dir, 'arm_joint_efforts.png')
    plt.savefig(p2, dpi=180)
    plt.close(fig)
    print(f"Saved {p2}")


def plot_rover(rover_data, out_dir):
    t = rover_data['time_s'].copy()
    depth = rover_data['depth_m'].copy()
    err_px = rover_data['lateral_err_px'].copy()
    v_cmd = rover_data['v_cmd'].copy()
    w_cmd = rover_data['w_cmd'].copy()

    # Insert NaNs across navigation pauses (dt > 0.8s) so lines do not bridge across arm manipulation
    gaps = np.where(np.diff(t) > 0.8)[0]
    for idx in reversed(gaps):
        t = np.insert(t, idx + 1, np.nan)
        depth = np.insert(depth, idx + 1, np.nan)
        err_px = np.insert(err_px, idx + 1, np.nan)
        v_cmd = np.insert(v_cmd, idx + 1, np.nan)
        w_cmd = np.insert(w_cmd, idx + 1, np.nan)

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    axes[0].plot(t, depth, 'b-', linewidth=1.6, label='Beacon Depth [m]')
    axes[0].set_ylabel('Depth [m]')
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc='upper right')

    axes[1].plot(t, err_px, 'm-', linewidth=1.6, label='IBVS Lateral Error [px]')
    axes[1].axhline(0.0, color='k', linestyle=':', linewidth=1.0)
    axes[1].set_ylabel('Pixel Error [px]')
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc='upper right')

    axes[2].plot(t, v_cmd, 'g-', linewidth=1.6, label='Linear v [m/s]')
    axes[2].plot(t, w_cmd, 'r--', linewidth=1.4, label='Angular w [rad/s]')
    axes[2].set_ylabel('Velocity')
    axes[2].set_xlabel('Time [s]')
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(loc='upper right')

    fig.suptitle('Rover Vision-Based Navigation (IBVS + LiDAR Obstacle Avoidance)', fontsize=13)
    plt.tight_layout()
    p3 = os.path.join(out_dir, 'rover_navigation_profile.png')
    plt.savefig(p3, dpi=180)
    plt.close(fig)
    print(f"Saved {p3}")

    # 4. 2D Trajectory Map in Workshop World (odom shifted by Rover spawn (-2.20, -1.50))
    xw = rover_data['x_odom'] - 2.20
    yw = rover_data['y_odom'] - 1.50
    fig, ax = plt.subplots(figsize=(8.5, 6.2))
    # Draw workspace boundaries & stations
    ax.add_patch(plt.Rectangle((-4.0, -3.0), 8.0, 6.0, fill=False, edgecolor='black', linewidth=2.0))
    ax.add_patch(plt.Rectangle((-1.075, -0.775), 0.45, 0.45, color='gray', alpha=0.75, label='Obstacles'))
    ax.add_patch(plt.Rectangle((-0.675, 0.325), 0.45, 0.45, color='gray', alpha=0.75))
    ax.add_patch(plt.Rectangle((1.35, -0.60), 0.90, 1.20, color='#8c7355', alpha=0.7, label='Workbench'))
    ax.add_patch(plt.Rectangle((-2.575, -1.875), 0.75, 0.75, color='darkgray', alpha=0.35, label='Input Bay'))
    ax.add_patch(plt.Rectangle((-2.525, 1.425), 0.85, 0.85, color='deepskyblue', alpha=0.35, label='Shipping Bay'))
    ax.plot(xw, yw, 'b-', linewidth=2.2, label='Rover Path (Vision + LiDAR)')
    ax.scatter([xw[0]], [yw[0]], color='green', s=90, zorder=5, label='Start')
    ax.scatter([xw[-1]], [yw[-1]], color='magenta', s=90, marker='*', zorder=5, label='Delivered')
    ax.set_xlim(-4.2, 4.2)
    ax.set_ylim(-3.2, 3.2)
    ax.set_aspect('equal')
    ax.set_xlabel('World X [m]')
    ax.set_ylabel('World Y [m]')
    ax.set_title('Rover 2D Trajectory in Custom Workshop World')
    ax.grid(True, alpha=0.3)
    ax.legend(loc='upper right', fontsize=8)
    plt.tight_layout()
    p4 = os.path.join(out_dir, 'rover_trajectory_2d.png')
    plt.savefig(p4, dpi=180)
    plt.close(fig)
    print(f"Saved {p4}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--arm-csv', default='/tmp/arm_telemetry.csv')
    parser.add_argument('--rover-csv', default='/tmp/rover_nav_telemetry.csv')
    parser.add_argument('--out-dir', default='/home/user/ros2_ws/results')
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    arm_data = load_csv(args.arm_csv)
    rover_data = load_csv(args.rover_csv)
    if arm_data is not None:
        plot_arm(arm_data, args.out_dir)
        rms_mm = float(np.sqrt(np.mean(arm_data['pos_err'] ** 2)) * 1000.0)
        mean_mm = float(np.mean(arm_data['pos_err']) * 1000.0)
        max_tau = float(np.max(np.abs(np.vstack([arm_data[f'tau{i}'] for i in range(4)]))))
        print(f"[ARM STATS] samples={len(arm_data['time_s'])}, mean_err={mean_mm:.2f} mm, rms_err={rms_mm:.2f} mm, max_|tau|={max_tau:.2f} Nm")
    if rover_data is not None:
        plot_rover(rover_data, args.out_dir)
        print(f"[ROVER STATS] samples={len(rover_data['time_s'])}, min_lidar={np.min(rover_data['min_lidar_m']):.3f} m")


if __name__ == '__main__':
    main()
