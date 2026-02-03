#!/usr/bin/env python3

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import os

from apriltag_precision_landing.utils.metrics import landing_error, tracking_rmse, tag_position_stability

# ------------------------- CONFIG -------------------------
CSV_FILE = "../px4_logs/tf_state_log_02_03_12_56.csv"

# ------------------------- LOAD and PROCESS DATA -------------------------
def load_and_clean(csv_file):
    print(f"[INFO] Loading data from {csv_file}...")

    df = pd.read_csv(csv_file)
    print("[INFO] Original rows:", len(df))

    df = df.apply(pd.to_numeric, errors='coerce')       # Convert non-numeric to NaN

    # Drop rows with any NaN values
    df = df.dropna(subset=[
        'drone_enu_x', 'drone_enu_y', 'drone_enu_z',
        'tag_map_x', 'tag_map_y', 'tag_map_z'
    ], how='all')

    print("[INFO] Cleaned rows:", len(df))
    return df

# ------------------------- Plotting Utils -------------------------
def set_axes_equal(ax):
    '''
        Make 3D plot axes equal scale.
    '''

    limits = np.array([
                        ax.get_xlim3d(),
                        ax.get_ylim3d(),
                        ax.get_zlim3d()
                    ])

    spans = abs(limits[:, 1] - limits[:, 0])
    centers = np.mean(limits, axis=1)

    radius = 0.5 * max(spans)

    ax.set_xlim3d([centers[0] - radius, centers[0] + radius])
    ax.set_ylim3d([centers[1] - radius, centers[1] + radius])
    ax.set_zlim3d([centers[2] - radius, centers[2] + radius])

# ------------------------- Metrics Computation -------------------------
def compute_landing_error(df):
    '''
        Compute and print landing error metrics.
    '''
    # Last valid drone positions in ENU frame
    drone_xy = df[['drone_enu_x', 'drone_enu_y']].dropna().iloc[-1].values
    
    # Average AprilTag position (robust)
    tag_xy = df[['tag_map_x', 'tag_map_y']].dropna().mean().values

    # Compute errors
    error = landing_error(drone_xy, tag_xy)

    print('\n================= Landing Accuracy Metrics =================')
    print(f"Landing Error (Euclidean distance): {error:.3f} meters")

    return error

def compute_tracking_rmse(df):
    '''
        Measure how noisy the relative pose estimates are using RMSE.
    '''
    rel_xyz = df[['rel_x', 'rel_y', 'rel_z']].dropna().values

    rmse_x, rmse_y, rmse_z = tracking_rmse(rel_xyz)

    print('\n================= Tracking RMSE Metrics (Drone wrt Tag) =================')
    print(f"RMSE X: {rmse_x:.3f} meters")
    print(f"RMSE Y: {rmse_y:.3f} meters")
    print(f"RMSE Z: {rmse_z:.3f} meters")

    return rmse_x, rmse_y, rmse_z

def compute_tag_stability(df):
    '''
        Measure how stable the AprilTag position estimates are in the map frame.
        AprilTag position should be static, so lower RMSE indicates better stability.
    '''
    tag_xyz = df[['tag_map_x', 'tag_map_y', 'tag_map_z']].dropna().values

    std_x, std_y, std_z = tag_position_stability(tag_xyz)

    print('\n================= AprilTag Position Stability (Map Frame) =================')
    print(f"Std Dev X: {std_x:.3f} meters")
    print(f"Std Dev Y: {std_y:.3f} meters")
    print(f"Std Dev Z: {std_z:.3f} meters")

    return std_x, std_y, std_z

# ------------------------- Plotting Functions -------------------------
def plot_trajectories(df):

    fig = plt.figure(figsize=(11, 9))
    ax = fig.add_subplot(111, projection='3d')

    # ---------------- NED Trajectory ----------------
    if not df[['drone_ned_x']].dropna().empty:
        ned = df[['drone_ned_x', 'drone_ned_y', 'drone_ned_z']].dropna()
        ax.plot(ned['drone_ned_x'], ned['drone_ned_y'], ned['drone_ned_z'],
                label='Drone NED', linewidth=2)

    # ---------------- ENU Trajectory ----------------
    if not df[['drone_enu_x']].dropna().empty:
        enu = df[['drone_enu_x', 'drone_enu_y', 'drone_enu_z']].dropna()
        ax.plot(enu['drone_enu_x'], enu['drone_enu_y'], enu['drone_enu_z'],
                label='Drone ENU', linewidth=2)

    # ---------------- Relative Pose of Drone to Tag Trajectory ----------------
    if not df[['rel_x']].dropna().empty:
        rel = df[['rel_x', 'rel_y', 'rel_z']].dropna()
        ax.plot(rel['rel_x'], rel['rel_y'], rel['rel_z'],
                label='Relative Pose (Drone→Tag)', linewidth=2)

    # ---------------- AprilTag Map Position ----------------
    if not df[['tag_map_x']].dropna().empty:
        tag = df[['tag_map_x', 'tag_map_y', 'tag_map_z']].dropna()
        ax.scatter(tag['tag_map_x'], tag['tag_map_y'], tag['tag_map_z'],
                   label='AprilTag Map Position', s=40)

    # ---------------- Plot Formatting ----------------

    ax.set_title("PX4 Precision Landing — Trajectory Comparison", fontsize=14)

    ax.set_xlabel("X (meters)")
    ax.set_ylabel("Y (meters)")
    ax.set_zlabel("Z (meters)")

    ax.legend()
    set_axes_equal(ax)

    plt.tight_layout()
    plt.show()

def plot_landing_error_over_time(df):

    valid = df[['time','drone_enu_x','drone_enu_y','tag_map_x','tag_map_y']].dropna()

    error = np.sqrt(
        (valid['drone_enu_x'] - valid['tag_map_x'])**2 +
        (valid['drone_enu_y'] - valid['tag_map_y'])**2
    )

    plt.figure(figsize=(9,4))
    plt.plot(valid['time'], error)
    plt.xlabel("Time (s)")
    plt.ylabel("XY Error (m)")
    plt.title("Landing Error Convergence")
    plt.grid()
    plt.show()

def plot_altitude(df):

    z = df[['time','drone_enu_z']].dropna()

    plt.figure(figsize=(9,4))
    plt.plot(z['time'], z['drone_enu_z'])
    plt.xlabel("Time (s)")
    plt.ylabel("Altitude (m)")
    plt.title("Altitude Profile")
    plt.grid()
    plt.show()

# ------------------------- MAIN -------------------------
def main():

    if not os.path.exists(CSV_FILE):
        print("[ERROR] CSV file not found:", CSV_FILE)
        return

    df = load_and_clean(CSV_FILE)
    
    # Compute Metrics
    compute_landing_error(df)
    compute_tracking_rmse(df)
    compute_tag_stability(df)

    plot_trajectories(df)
    plot_landing_error_over_time(df)
    plot_altitude(df)

if __name__ == "__main__":
    main()