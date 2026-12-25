import csv, numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

rows = list(csv.DictReader(open("swerve_rec5.csv")))
t0 = int(rows[0]["t_ns"])
t = np.array([(int(r["t_ns"]) - t0) / 1e9 for r in rows])
def sig(n): return np.array([float(r[n]) for r in rows])
mode = np.array([int(r["mode"]) for r in rows])
wz, vx, vy = sig("wz"), sig("vx"), sig("vy")
steer = ["front_left", "front_right", "rear_left", "rear_right"]
cols = ["#2563EB", "#DC2626", "#059669", "#D97706"]

# ---------- overview ----------
fig, axs = plt.subplots(4, 1, figsize=(14, 11), sharex=True)
fig.patch.set_facecolor("white")
for ax in axs:
    ax.axvspan(t[mode == 2][0], t[mode == 2][-1], color="#F0FDF4", zorder=0)
    ax.grid(True, color="#E5E7EB", lw=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
axs[0].plot(t, wz, color="#111827", lw=0.9, label="wz")
axs[0].plot(t, vx, color="#6B7280", lw=0.9, label="vx")
axs[0].plot(t, vy, color="#9CA3AF", lw=0.9, label="vy")
axs[0].set_ylabel("command")
axs[0].legend(ncol=3, frameon=False, fontsize=9, loc="upper right")
axs[0].set_title("FIXED run (rec5): steer torque -45°  |  green = swerve mode 2 active", fontsize=12, pad=8)
for s, c in zip(steer, cols):
    axs[1].plot(t, sig(s + "_steer2dummy_joint_vel"), color=c, lw=0.7, label=s.replace("_", " "))
axs[1].set_ylabel("steer velocity [rad/s]")
axs[1].legend(ncol=4, frameon=False, fontsize=9, loc="upper right")
axs[1].set_title("steering velocity: no more 10 Hz limit cycle (max ~9 rad/s on transients)", fontsize=10, loc="left")
for s, c in zip(steer, cols):
    axs[2].plot(t, sig(s + "_steer2dummy_joint_eff"), color=c, lw=0.7)
axs[2].set_ylabel("steer torque [Nm]")
axs[2].set_title("steering torque: saturated ±1.8 Nm chatter gone (max 0.44 Nm)", fontsize=10, loc="left")
for s, c in zip(steer, cols):
    axs[3].plot(t, sig(s + "_wheel2steer_joint_vel"), color=c, lw=0.7)
axs[3].set_ylabel("wheel speed [rad/s]")
axs[3].set_xlabel("time since recorder start [s]")
axs[3].set_title("drive wheel speed", fontsize=10, loc="left")
for ax in axs:
    ax.tick_params(labelsize=9)
fig.tight_layout()
fig.savefig("swerve_fixed_overview.png", dpi=160)
print("saved swerve_fixed_overview.png")

# ---------- zoom: rotate pulse and translate pulse ----------
for label, a, b in [("rotate", 45.3, 46.7), ("translate", 86.2, 87.4)]:
    z = (t >= a) & (t <= b)
    fig2, axs2 = plt.subplots(3, 1, figsize=(13, 8.5), sharex=True)
    fig2.patch.set_facecolor("white")
    for ax in axs2:
        ax.grid(True, color="#E5E7EB", lw=0.6)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
    axs2[0].plot(t[z], wz[z], color="#111827", lw=1.3, label="wz")
    axs2[0].plot(t[z], vx[z], color="#2563EB", lw=1.1, label="vx")
    axs2[0].plot(t[z], vy[z], color="#059669", lw=1.1, label="vy")
    axs2[0].set_ylabel("command")
    axs2[0].legend(ncol=3, frameon=False, fontsize=9, loc="upper right")
    axs2[0].set_title(f"zoom {label} {a}-{b} s: operator stick input", fontsize=11, loc="left")
    for s, c in zip(steer, cols):
        axs2[1].plot(t[z], sig(s + "_steer2dummy_joint_pos")[z], color=c, lw=1.1, label=s.replace("_", " "))
    axs2[1].set_ylabel("steer angle [rad]")
    axs2[1].legend(ncol=4, frameon=False, fontsize=9, loc="upper right")
    axs2[1].set_title("steer angle: smooth rotation to target, settles", fontsize=11, loc="left")
    for s, c in zip(steer, cols):
        axs2[2].plot(t[z], sig(s + "_wheel2steer_joint_vel")[z], color=c, lw=1.1)
    axs2[2].set_ylabel("wheel speed [rad/s]")
    axs2[2].set_xlabel("time since recorder start [s]")
    axs2[2].set_title("wheel speed", fontsize=11, loc="left")
    fig2.tight_layout()
    fn = f"swerve_fixed_{label}.png"
    fig2.savefig(fn, dpi=160)
    print("saved", fn)
