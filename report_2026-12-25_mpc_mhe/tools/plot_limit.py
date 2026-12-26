import csv, numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

rows = list(csv.DictReader(open("swerve_rec.csv")))
t0 = int(rows[0]["t_ns"])
t = np.array([(int(r["t_ns"]) - t0) / 1e9 for r in rows])
w = (t >= 10.787) & (t <= 15.403)

def sig(n):
    return np.array([float(r[n]) for r in rows])

steer = ["front_left", "front_right", "rear_left", "rear_right"]
cols = ["#2563EB", "#DC2626", "#059669", "#D97706"]

fig, axs = plt.subplots(1, 2, figsize=(14, 5.4))
fig.patch.set_facecolor("white")
for ax in axs:
    ax.grid(True, color="#E5E7EB", lw=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)

# left: FFT of steer velocity
for s, c in zip(steer, cols):
    v = sig(s + "_steer2dummy_joint_vel")[w]
    v = v - v.mean()
    dt = np.median(np.diff(t[w]))
    f = np.fft.rfftfreq(len(v), dt)
    A = np.abs(np.fft.rfft(v)) * 2 / len(v)
    m = f <= 40
    axs[0].plot(f[m], A[m], color=c, lw=1.0, label=s.replace("_", " "))
axs[0].set_xlim(0, 40)
axs[0].set_xlabel("frequency [Hz]")
axs[0].set_ylabel("steer velocity amplitude [rad/s]")
axs[0].set_title("spectrum of steering velocity: one sharp line at ~10 Hz", fontsize=11, loc="left")
axs[0].legend(frameon=False, fontsize=9, loc="upper right")

# right: single wheel time series with twin axis
s = "rear_left"
p_ = sig(s + "_steer2dummy_joint_pos")
e_ = sig(s + "_steer2dummy_joint_eff")
v_ = sig(s + "_steer2dummy_joint_vel")
sub = w & (t >= 12.4) & (t <= 13.0)
ax2 = axs[1].twinx()
axs[1].plot(t[sub], p_[sub], color="#2563EB", lw=1.4, label="steer angle [rad]")
axs[1].axhline(0, color="#D1D5DB", lw=0.7)
axs[2-1].set_ylabel("steer angle [rad]", color="#2563EB")
ax2.plot(t[sub], e_[sub], color="#DC2626", lw=1.2, label="steer torque [Nm]")
ax2.axhline(0, color="#E5E7EB", lw=0.7)
ax2.set_ylim(-2.6, 2.6)
ax2.set_ylabel("steer torque [Nm]", color="#DC2626")
for sp in ("top",):
    ax2.spines[sp].set_visible(False)
axs[1].set_xlabel("time [s]")
axs[1].set_title("rear_left wheel (12.4-13.0 s): angle chatters around 0, torque saturates then flips", fontsize=11, loc="left")
ln1, lb1 = axs[1].get_legend_handles_labels()
ln2, lb2 = ax2.get_legend_handles_labels()
axs[1].legend(ln1 + ln2, lb1 + lb2, frameon=False, fontsize=9, loc="lower right")

fig.tight_layout()
fig.savefig("swerve_limit_cycle.png", dpi=160)
print("saved")
