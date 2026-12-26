"""通用数值计算。缺失测量用 NaN 表示，不参与数值统计。"""

import numpy as np


def rmse(error):
    error = np.asarray(error, dtype=float)
    valid = error[np.isfinite(error)]
    return np.sqrt(np.mean(valid ** 2)) if valid.size else np.nan


def stats(values):
    values = np.asarray(values, dtype=float)
    x = values[np.isfinite(values)]
    if not x.size:
        return {"count": 0, "mean": np.nan, "std": np.nan, "rms": np.nan,
                "abs_p99": np.nan, "abs_max": np.nan}
    return {
        "count": x.size,
        "mean": np.mean(x),
        "std": np.std(x),
        "rms": rmse(x),
        "abs_p99": np.percentile(np.abs(x), 99),
        "abs_max": np.max(np.abs(x)),
    }


def segments(mask, t, max_gap):
    """按工况和时间间隔切分，返回各连续段的切片。"""
    indices = np.flatnonzero(mask)
    if not indices.size:
        return []
    breaks = (np.diff(indices) > 1) | (np.diff(t[indices]) > max_gap)
    return [slice(group[0], group[-1] + 1)
            for group in np.split(indices, np.flatnonzero(breaks) + 1)]


def spectrum(t, values):
    """单个连续窗口内等间隔插值、去均值、加 Hann 窗，返回单边幅值谱。"""
    if len(t) < 8 or not np.all(np.isfinite(values)):
        raise ValueError("频谱窗口需要至少 8 个有效采样点")
    dt = np.diff(t)
    if np.min(dt) <= 0 or np.max(dt) > 3 * np.median(dt):
        raise ValueError("频谱窗口时间重复或存在长间断，请拆分后计算")
    grid = np.linspace(t[0], t[-1], len(t))
    x = np.interp(grid, t, values)
    window = np.hanning(len(x))
    amplitude = np.abs(np.fft.rfft((x - x.mean()) * window)) / window.sum()
    # 直流与偶数长度信号的 Nyquist 分量没有负频率配对。
    amplitude[1:None if len(x) % 2 else -1] *= 2
    frequency = np.fft.rfftfreq(len(x), grid[1] - grid[0])
    return frequency, amplitude
