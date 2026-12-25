import csv, numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

rows = list(csv.DictReader(open("swerve_rec.csv")))
t0 = int(rows[0]["t_ns"])
t = np.array([(int(r["t_ns"]) - t0) / 1e9 for r in rows])
mode = np.array([int(r["mode"]) for r in rows])

def sig(n):
    return np.array([float(r[n]) for r in rows])

steer = ["front_left", "front_right", "rear_left", "rear_right"]
cols = ["#2563EB", "#DC2626", "#059669", "#D97706"]

fig, axs = plt.subplots(5, 1, figsize=(14, 13), sharex=True,
                        gridspec_kw={"height_ratios": [1.1, 1.6, 1.6, 1.6, 1.2]})
fig.patch.set_facecolor("white")

# shade enabled window
w = (t >= 10.787) & (t <= 15.403)
for ax in axs:
    ax.axvspan(t[w][0], t[w][-1], color="#FEF3C7", zorder=0)
    ax.grid(True, color="#E5E7EB", lw=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)

# 1 mode
axs[0].step(t, mode, where="post", color="#111827", lw=1.3)
axs[0].set_ylabel("swerve_mode")
axs[0].set_yticks([0, 2])
axs[0].set_ylim(-0.3, 2.6)
axs[0].set_title("engibot chassis recording  2026-12-25  (mode 2 window 10.79-15.40 s, 125 Hz loop, vx=vy=wz=0)", fontsize=13, pad=10)

# 2 steering velocity
for s, c in zip(steer, cols):
    axs[1].plot(t, sig(s + "_steer2dummy_joint_vel"), color=c, lw=0.9, label=s.replace("_", " "))
axs[1].set_ylabel("steer velocity [rad/s]")
axs[1].legend(ncol=4, loc="upper right", frameon=False, fontsize=9)
axs[1].set_title("steering joint velocity  (±30 rad/s chatter, ~10.5 Hz)", fontsize=11, loc="left")

# 3 steering effort
for s, c in zip(steer, cols):
    axs[2].plot(t, sig(s + "_steer2dummy_joint_eff"), color=c, lw=0.9, label=s.replace("_", " "))
axs[2].set_ylabel("steer effort [Nm]")
axs[2].axhline(1.89, color="#9CA3AF", ls="--", lw=0.8)
axs[2].axhline(-1.89, color="#9CA3AF", ls="--", lw=0.8)
axs[2].set_title("steering torque feedback (saturated ±1.89 Nm)", fontsize=11, loc="left")

# 4 steering angle
for s, c in zip(steer, cols):
    p = sig(s + "_steer2dummy_joint_pos")
    axs[3].plot(t, p, color=c, lw=0.9, label=s.replace("_", " "))
axs[3].set_ylabel("steer angle [rad]")
axs[3].set_title("steering joint angle (front_left pinned at ±π)", fontsize=11, loc="left")

# 5 wheel speed
for s, c in zip(steer, cols):
    axs[4].plot(t, sig(s + "_wheel2steer_joint_vel"), color=c, lw=0.9)
axs[4].set_ylabel("wheel speed [rad/s]")
axs[4].set_xlabel("time since recorder start [s]")
axs[4].set_title("drive wheel speed (vx=vy=wz=0 command)", fontsize=11, loc="left")

for ax in axs:
    ax.tick_params(labelsize=9)
    ticks = ax.yaxis.get_major_ticks()
    for tk in ticks:
        tk.label1.set_color("#374151")

fig.tight_layout()
fig.savefig("swerve_overview.png", dpi=160)
print("saved swerve_overview.png")

# zoom on first part of mode window
fig2, axs2 = plt.subplots(3, 1, figsize=(14, 9.5), sharex=True)
fig2.patch.set_facecolor("white")
z = (t >= 12.4) & (t <= 13.4)
for ax in axs2:
    ax.axvspan(12.4, 13.4, color="#F9FAFB", zorder=0)
    ax.grid(True, color="#E5E7EB", lw=0.6)
    for s_ in ("top", "right"):
        ax.spines[s_].set_visible(False)
for s, c in zip(steer, cols):
    axs2[0].plot(t[z], sig(s + "_steer2dummy_joint_vel")[z], color=c, lw=1.1, label=s.replace("_", " "))
axs2[0].set_ylabel("steer velocity [rad/s]")
axs2[0].legend(ncol=4, loc="upper right", frameon=False, fontsize=9)
axs2[0].set_title("zoom 12.4-13.4 s : steer velocity", fontsize=12, loc="left")
for s, c in zip(steer, cols):
    axs2[1].plot(t[z], sig(s + "_steer2dummy_joint_eff")[z], color=c, lw=1.1)
axs2[1].set_ylabel("steer effort [Nm]")
axs2[1].set_title("zoom 12.4-13.4 s : steer torque (bang-bang between saturation rails)", fontsize=12, loc="left")
for s, c in zip(steer, cols):
    axs2[2].plot(t[z], sig(s + "_steer2dummy_joint_pos")[z], color=c, lw=1.1)
axs2[2].set_ylabel("steer angle [rad]")
axs2[2].set_xlabel("time since recorder start [s]")
axs2[2].set_title("zoom 12.4-13.4 s : steer angle stays around 0 (not following a moving target)", fontsize=12, loc="left")
for ax in axs2:
    ax.tick_params(labelsize=9)
fig2.tight_layout()
fig2.savefig("swerve_zoom.png", dpi=160)
print("saved swerve_zoom.png")
