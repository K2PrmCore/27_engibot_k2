"""板端无屏绘图。机构脚本直接使用 Matplotlib 的 Figure 和 Axes。"""

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


COLORS = ("#2563EB", "#059669", "#D97706", "#DC2626", "#7C3AED", "#475569")


def subplots(n):
    fig, axes = plt.subplots(n, 1, figsize=(12, 2.25 * n + 0.65),
                             sharex=True, squeeze=False, layout="constrained")
    for ax in axes[:, 0]:
        ax.set_prop_cycle(color=COLORS)
        ax.grid(color="#E5E7EB", linewidth=0.7)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.margins(x=0.01)
    return fig, axes[:, 0]


def save(fig, path):
    for ax in fig.axes:
        handles, labels = ax.get_legend_handles_labels()
        if handles and not ax.get_legend():
            ax.legend(loc="upper right", ncol=min(len(labels), 4), fontsize=8)
        for line in ax.lines:
            if len(line.get_xdata()) == 1:
                line.set_marker("o")
    if not fig.axes[-1].get_xlabel():
        fig.axes[-1].set_xlabel("Time [s]")
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=135)
    plt.close(fig)
