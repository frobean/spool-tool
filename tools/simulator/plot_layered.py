#!/usr/bin/env python3
"""
Plot layered controller simulation results
"""

import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import numpy as np

# Set up the figure with multiple subplots
fig = plt.figure(figsize=(14, 12))
gs = gridspec.GridSpec(3, 2, figure=fig, hspace=0.3, wspace=0.25)

# ============================================================================
# Plot 1: Feedforward Learning (top left)
# ============================================================================
ax1 = fig.add_subplot(gs[0, 0])

df = pd.read_csv('out/layered_ff_learning.csv', comment='#')
ax1.plot(df['time'], df['boost_target'], 'b--', label='Boost Target', linewidth=1.5)
ax1.plot(df['time'], df['boost_actual'], 'r-', label='Boost Actual', linewidth=1.5)
ax1.axhline(y=7.0, color='orange', linestyle=':', alpha=0.7, label='Max Boost (7 PSI)')
ax1.axhline(y=9.0, color='red', linestyle=':', alpha=0.7, label='Overboost (9 PSI)')

ax1.set_xlabel('Time (s)')
ax1.set_ylabel('Boost (PSI)')
ax1.set_title('Feedforward with Slow Learning')
ax1.legend(loc='upper right', fontsize=8)
ax1.set_ylim(-0.5, 10)
ax1.grid(True, alpha=0.3)

# Add throttle shading
throttle = df['throttle'].values
time = df['time'].values
for i in range(len(time)-1):
    if throttle[i] > 0.5:
        ax1.axvspan(time[i], time[i+1], alpha=0.1, color='green')

# ============================================================================
# Plot 2: Learning Convergence (top right)
# ============================================================================
ax2 = fig.add_subplot(gs[0, 1])

ax2.plot(df['time'], df['duty_scale'], 'g-', label='Duty Scale (learned)', linewidth=2)
ax2.axhline(y=0.70, color='gray', linestyle='--', alpha=0.5, label='Initial (0.70)')
ax2.axhline(y=1.0, color='blue', linestyle='--', alpha=0.5, label='Unity (1.0)')

ax2.set_xlabel('Time (s)')
ax2.set_ylabel('Duty Scale Factor')
ax2.set_title('Learning Convergence')
ax2.legend(loc='upper right', fontsize=8)
ax2.set_ylim(0.5, 1.1)
ax2.grid(True, alpha=0.3)

# Shade steady-state periods
is_steady = df['is_steady'].values
for i in range(len(time)-1):
    if is_steady[i]:
        ax2.axvspan(time[i], time[i+1], alpha=0.2, color='yellow')

# ============================================================================
# Plot 3: Hard Limits Protection (middle left)
# ============================================================================
ax3 = fig.add_subplot(gs[1, 0])

df_hard = pd.read_csv('out/layered_hard_limits.csv', comment='#')
ax3.plot(df_hard['time'], df_hard['boost_actual'], 'r-', label='Boost Actual', linewidth=2)
ax3.plot(df_hard['time'], df_hard['duty_requested']*10, 'b--', label='Duty Requested (×10)', linewidth=1, alpha=0.7)
ax3.plot(df_hard['time'], df_hard['duty_final']*10, 'g-', label='Duty Final (×10)', linewidth=1.5)

ax3.axhline(y=9.0, color='red', linestyle=':', linewidth=2, label='Overboost Threshold')
ax3.axhline(y=7.0, color='orange', linestyle=':', alpha=0.7, label='Max Boost')
ax3.axhline(y=6.0, color='gray', linestyle=':', alpha=0.5, label='60% Duty Limit (×10)')

ax3.set_xlabel('Time (s)')
ax3.set_ylabel('Boost (PSI) / Duty×10')
ax3.set_title('Hard Limits Protection (90% Duty Request)')
ax3.legend(loc='upper right', fontsize=8)
ax3.set_ylim(-0.5, 12)
ax3.grid(True, alpha=0.3)

# Shade overboost periods
in_overboost = df_hard['in_overboost'].values
time_hard = df_hard['time'].values
for i in range(len(time_hard)-1):
    if in_overboost[i]:
        ax3.axvspan(time_hard[i], time_hard[i+1], alpha=0.3, color='red')

# ============================================================================
# Plot 4: Learning Improvement - First vs Second WOT (middle right)
# ============================================================================
ax4 = fig.add_subplot(gs[1, 1])

df_imp = pd.read_csv('out/layered_learning_improvement.csv', comment='#')
ax4.plot(df_imp['time'], df_imp['boost_target'], 'b--', label='Boost Target', linewidth=1.5)
ax4.plot(df_imp['time'], df_imp['boost_actual'], 'r-', label='Boost Actual', linewidth=1.5)
ax4.plot(df_imp['time'], -df_imp['boost_error'], 'k-', label='Error (act-tgt)', linewidth=1, alpha=0.7)

ax4.axhline(y=0, color='gray', linestyle='-', alpha=0.3)
ax4.axhline(y=7.0, color='orange', linestyle=':', alpha=0.7)

ax4.set_xlabel('Time (s)')
ax4.set_ylabel('Boost (PSI)')
ax4.set_title('First WOT vs Second WOT (Learning Improvement)')
ax4.legend(loc='upper right', fontsize=8)
ax4.set_ylim(-1, 9)
ax4.grid(True, alpha=0.3)

# Add annotations for WOT events
ax4.annotate('1st WOT', xy=(3.5, 7.5), fontsize=10, ha='center')
ax4.annotate('2nd WOT', xy=(9.5, 7.5), fontsize=10, ha='center')

# ============================================================================
# Plot 5: Duty Scale & Boost Error over time (bottom left)
# ============================================================================
ax5 = fig.add_subplot(gs[2, 0])

ax5_twin = ax5.twinx()

ax5.plot(df_imp['time'], df_imp['duty_scale'], 'g-', label='Duty Scale', linewidth=2)
ax5_twin.plot(df_imp['time'], df_imp['boost_error'], 'r-', label='Boost Error', linewidth=1.5, alpha=0.7)

ax5.set_xlabel('Time (s)')
ax5.set_ylabel('Duty Scale', color='green')
ax5_twin.set_ylabel('Boost Error (PSI)', color='red')
ax5.set_title('Learning Progress')
ax5.tick_params(axis='y', labelcolor='green')
ax5_twin.tick_params(axis='y', labelcolor='red')
ax5.grid(True, alpha=0.3)

# Shade WOT regions
throttle_imp = df_imp['throttle'].values
time_imp = df_imp['time'].values
for i in range(len(time_imp)-1):
    if throttle_imp[i] > 0.5:
        ax5.axvspan(time_imp[i], time_imp[i+1], alpha=0.1, color='green')

# ============================================================================
# Plot 6: Summary Stats (bottom right)
# ============================================================================
ax6 = fig.add_subplot(gs[2, 1])
ax6.axis('off')

# Calculate statistics
first_wot = df_imp[(df_imp['time'] >= 2.0) & (df_imp['time'] < 5.0)]
second_wot = df_imp[(df_imp['time'] >= 8.0) & (df_imp['time'] < 11.0)]

first_peak_boost = first_wot['boost_actual'].max()
first_steady_boost = first_wot[first_wot['time'] > 4.0]['boost_actual'].mean()
first_target = first_wot['boost_target'].mean()
first_scale_end = first_wot['duty_scale'].iloc[-1]

second_peak_boost = second_wot['boost_actual'].max()
second_steady_boost = second_wot[second_wot['time'] > 10.0]['boost_actual'].mean()
second_target = second_wot['boost_target'].mean()
second_scale_end = second_wot['duty_scale'].iloc[-1]

summary_text = f"""
LAYERED CONTROLLER SUMMARY
==========================

Configuration:
  Initial Duty Scale:    0.70 (30% conservative)
  Learning Time Const:   2.0 seconds
  Duty Limit:           60% max
  Overboost Threshold:   9.0 PSI

First WOT Event (t=2-5s):
  Target:               {first_target:.2f} PSI
  Peak Actual:          {first_peak_boost:.2f} PSI
  Steady-State:         {first_steady_boost:.2f} PSI
  Error:                {first_steady_boost - first_target:+.2f} PSI
  Duty Scale (end):     {first_scale_end:.3f}

Second WOT Event (t=8-11s):
  Target:               {second_target:.2f} PSI
  Peak Actual:          {second_peak_boost:.2f} PSI
  Steady-State:         {second_steady_boost:.2f} PSI
  Error:                {second_steady_boost - second_target:+.2f} PSI
  Duty Scale (end):     {second_scale_end:.3f}

Improvement:
  Peak Overshoot:       {first_peak_boost - second_peak_boost:+.2f} PSI reduction
  Steady Error:         {abs(first_steady_boost - first_target) - abs(second_steady_boost - second_target):+.2f} PSI improvement
  Scale Learning:       {first_scale_end:.3f} → {second_scale_end:.3f}
"""

ax6.text(0.05, 0.95, summary_text, transform=ax6.transAxes, fontsize=9,
         verticalalignment='top', fontfamily='monospace',
         bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))

plt.suptitle('SpoolTool Layered Controller Simulation', fontsize=14, fontweight='bold')
plt.savefig('out/layered_controller_analysis.png', dpi=150, bbox_inches='tight')
plt.close()

print("Plot saved to out/layered_controller_analysis.png")
