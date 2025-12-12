#!/usr/bin/env python3
"""
Generate analysis plots (Clean 2x2 Layout - No Trajectory)
"""
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
import os
import sys

def generate_analysis_plots(log_dir):
    print(f"Generating clean plots for: {log_dir}")
    
    # --- Load Data ---
    try:
        joint_df = pd.read_csv(os.path.join(log_dir, 'joint_states.csv'))
    except FileNotFoundError:
        print("Error: joint_states.csv not found.")
        return

    try:
        force_df = pd.read_csv(os.path.join(log_dir, 'forces.csv'))
        has_forces = True
    except FileNotFoundError:
        has_forces = False

    # --- Smart Cropping (Remove Dead Air) ---
    is_moving = (joint_df[[f'joint_{i}_vel' for i in range(1,7)]].abs() > 0.01).any(axis=1)
    if is_moving.any():
        last_move_idx = is_moving[::-1].idxmax()
        # Use .loc for label-based indexing safety
        end_time = joint_df.loc[last_move_idx]['timestamp'] + 5.0
        
        joint_df = joint_df[joint_df['timestamp'] <= end_time]
        if has_forces:
            force_df = force_df[force_df['timestamp'] <= end_time]
    
    # --- Setup Figure (2x2 Grid + Bottom Space for Stats) ---
    fig = plt.figure(figsize=(16, 12))
    # Adjust spacing to leave room at the bottom for text
    plt.subplots_adjust(bottom=0.2, hspace=0.3)
    
    # 1. Joint Positions (Top Left)
    ax1 = fig.add_subplot(2, 2, 1)
    for i in range(1, 7):
        col = f'joint_{i}_pos'
        if col in joint_df.columns:
            ax1.plot(joint_df['timestamp'], joint_df[col], label=f'J{i}', linewidth=1.5)
    ax1.set_title('Joint Positions (Rad)', fontweight='bold')
    ax1.set_xlabel('Time (s)')
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize='x-small', loc='upper right')

    # 2. Joint Velocities (Top Right)
    ax2 = fig.add_subplot(2, 2, 2)
    for i in range(1, 7):
        col = f'joint_{i}_vel'
        if col in joint_df.columns:
            ax2.plot(joint_df['timestamp'], joint_df[col], label=f'J{i}', linewidth=1.0)
    ax2.set_title('Joint Velocities (Rad/s)', fontweight='bold')
    ax2.set_xlabel('Time (s)')
    ax2.grid(True, alpha=0.3)

    # 3. Interaction Force (Bottom Left)
    ax3 = fig.add_subplot(2, 2, 3)
    if has_forces and not force_df.empty:
        raw_force = force_df['magnitude']
        # Apply Smoothing
        smooth_force = raw_force.rolling(window=15, center=True).mean()
        
        ax3.plot(force_df['timestamp'], raw_force, color='lightcoral', alpha=0.3, label='Raw Signal')
        ax3.plot(force_df['timestamp'], smooth_force, color='red', linewidth=2.0, label='Filtered Force')
        
        # Add Safety Limit Line
        ax3.axhline(25.0, color='black', linestyle='--', label='Safety Limit (25N)')
        ax3.fill_between(force_df['timestamp'], 0, 25, color='green', alpha=0.05)
        
        ax3.set_title('Interaction Force / Impedance Error (N)', fontweight='bold')
        ax3.set_xlabel('Time (s)')
        ax3.legend(loc='upper right')
        ax3.grid(True, alpha=0.3)
    else:
        ax3.text(0.5, 0.5, "No Force Data Logged", ha='center')

    # 4. Motion Smoothness (Bottom Right)
    ax4 = fig.add_subplot(2, 2, 4)
    dt = joint_df['timestamp'].diff().mean()
    if dt > 0:
        for i in range(1, 7):
            vel_col = f'joint_{i}_vel'
            if vel_col in joint_df.columns:
                # Calculate Filtered Jerk
                velocity = joint_df[vel_col]
                velocity_smooth = velocity.rolling(window=8, center=True).mean()
                acc = velocity_smooth.diff() / dt
                acc_smooth = acc.rolling(window=20, center=True).mean()
                jerk = acc_smooth.diff() / dt
                ax4.plot(joint_df['timestamp'], jerk, alpha=0.6, linewidth=0.8)

    ax4.set_title('Motion Smoothness / Jerk (Rad/s^3)', fontweight='bold')
    ax4.set_xlabel('Time (s)')
    ax4.autoscale(enable=True, axis='y', tight=True)
    ax4.grid(True, alpha=0.3)

    # --- Stats Footer ---
    if not joint_df.empty:
        duration = joint_df['timestamp'].max() - joint_df['timestamp'].min()
        peak_vel = joint_df[[f'joint_{i}_vel' for i in range(1,7)]].abs().max().max()
        
        stats_text = (
            f"PERFORMANCE METRICS\n"
            f"--------------------------------------------------\n"
            f"Total Execution Time:   {duration:.2f} s\n"
            f"Peak Joint Velocity:    {peak_vel:.3f} rad/s\n"
        )
        
        if has_forces and not force_df.empty:
            peak_force = force_df['magnitude'].max()
            avg_force = force_df['magnitude'].mean()
            stats_text += f"Peak Interaction Force: {peak_force:.2f} N\n"
            stats_text += f"Average Tracking Force: {avg_force:.2f} N"
        
        # Add text box at the bottom
        fig.text(0.5, 0.05, stats_text, ha='center', va='center',
                 fontsize=12, family='monospace',
                 bbox=dict(boxstyle='round', facecolor='white', alpha=0.9, edgecolor='gray'))

    # Save
    plot_path = os.path.join(log_dir, 'analysis_dashboard.png')
    plt.savefig(plot_path, dpi=300, bbox_inches='tight')
    print(f"Plot saved to: {plot_path}")

def main():
    # Find latest log
    log_base = os.path.expanduser("~/feeding_robot_ws/logs")
    if not os.path.exists(log_base): return
    runs = sorted([d for d in os.listdir(log_base) if d.startswith('run_')])
    if not runs: return
    
    latest_run = os.path.join(log_base, runs[-1])
    generate_analysis_plots(latest_run)

if __name__ == '__main__':
    main()