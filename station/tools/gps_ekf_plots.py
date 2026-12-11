"""GPS/EKF 实验对比图；数据筛选和历元配对由分析入口完成。"""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
import numpy as np
import pandas as pd

try:
    from .plot_ekf_logs import configure_plot_style
except ImportError:
    from plot_ekf_logs import configure_plot_style


BLUE = "#2864c5"
ORANGE = "#d18416"
GREEN = "#16856b"
RED = "#c54a48"
GREY = "#667085"


def _number(frame, name):
    """缺字段或非法值形成 NaN，不把未知值填成零。"""
    if name not in frame:
        return np.full(len(frame), np.nan)
    values = pd.to_numeric(frame[name], errors="coerce").to_numpy(dtype=float)
    return np.where(np.isfinite(values), values, np.nan)


def _flag(frame, name):
    if name not in frame:
        return np.zeros(len(frame), dtype=bool)
    return frame[name].fillna(False).to_numpy(dtype=bool)


def _age(frame, name):
    values = _number(frame, name)
    return np.where((values >= 0) & (values < 0xFFFFFFFF), values / 1000.0, np.nan)


def _line(ax, times, values, usable, connected, *, color, label, linewidth=1.3):
    """只连接连续的有效原始邻帧，跨缺失、重启和恢复的边保持断开。"""
    times, values = np.asarray(times), np.asarray(values)
    valid = np.asarray(usable) & np.isfinite(times) & np.isfinite(values)
    if not len(times):
        ax.plot([], [], color=color, label=label)
        return
    mask = valid[1:] & valid[:-1] & np.asarray(connected)[1:]
    points = np.column_stack((times, values))
    segments = np.stack((points[:-1], points[1:]), axis=1)[mask]
    if len(segments):
        ax.add_collection(LineCollection(segments, colors=color, linewidths=linewidth))
    # 保留无相邻连线的孤立有效点，不能只留下连续段。
    ax.plot(times[valid], values[valid], ".", color=color, markersize=1.5,
            alpha=0.65, label=label, linestyle="None")
    ax.autoscale_view()


def _continuity(frame, time_name="elapsed_s", max_gap_s=0.6):
    times = _number(frame, time_name)
    boot = _number(frame, "boot_id") if "boot_id" in frame else np.zeros(len(frame))
    connected = np.zeros(len(frame), dtype=bool)
    if len(frame) > 1:
        gap = np.diff(times)
        connected[1:] = ((gap > 0) & (gap <= max_gap_s) &
                         np.isfinite(gap) & (boot[1:] == boot[:-1]))
    return connected


def _new_fixes(epochs):
    selected = _flag(epochs, "gps_valid")
    if "epoch_new" in epochs:
        selected &= _flag(epochs, "epoch_new")
    return epochs.loc[selected]


def _pending_shade(axes, metrics):
    """短信准备窗口来自实际UGRDS状态，不用GPS空窗反推硬件模式。"""
    intervals = metrics.get("rdss_pending_intervals", [])
    for ax in axes:
        labelled = False
        for interval in intervals:
            start, end = interval.get("start_s"), interval.get("end_s")
            if start is None or end is None or not np.isfinite([start, end]).all() or end <= start:
                continue
            ax.axvspan(start / 60.0, end / 60.0, color=ORANGE, alpha=0.10,
                       linewidth=0, label="短信准备区间" if not labelled else None)
            labelled = True


def _save(fig, directory, name, title, caption):
    fig.suptitle(title, fontsize=15, fontweight="bold")
    fig.text(0.015, 0.012, caption, fontsize=9, color=GREY, va="bottom")
    bottom = 0.15 if fig.legends else 0.055
    fig.tight_layout(rect=(0, bottom, 1, 0.955), h_pad=1.5)
    path = directory / name
    fig.savefig(path, dpi=170, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    return {"name": f"figures/{name}", "title": title, "caption": caption}


def _horizontal(directory, ekf, epochs, recoveries):
    fig, axes = plt.subplots(1, 2, figsize=(14, 7))
    points = np.column_stack((_number(ekf, "pE"), _number(ekf, "pN")))
    valid = _flag(ekf, "horizontal_valid") & np.isfinite(points).all(axis=1)
    connected = _flag(ekf, "connect")
    aiding = _flag(ekf, "aiding")
    segments = np.stack((points[:-1], points[1:]), axis=1) if len(ekf) > 1 else np.empty((0, 2, 2))
    link = valid[:-1] & valid[1:] & connected[1:]
    aided_link = aiding[:-1] & aiding[1:]
    gps = _new_fixes(epochs)
    gps_e, gps_n = _number(gps, "gps_e"), _number(gps, "gps_n")
    gps_finite = np.isfinite(gps_e) & np.isfinite(gps_n)
    for ax in axes:
        for mask, color in ((link & aided_link, BLUE), (link & ~aided_link, ORANGE)):
            if mask.any():
                ax.add_collection(LineCollection(segments[mask], colors=color, linewidths=1.15, alpha=0.9))
        ax.scatter(points[valid, 0], points[valid, 1], s=2, c=GREY, alpha=0.15, zorder=1)
        ax.scatter(gps_e[gps_finite], gps_n[gps_finite], s=22, facecolors="none",
                   edgecolors=GREEN, linewidths=0.8, zorder=3)
        if len(recoveries):
            recovery_mask = ~_flag(recoveries, "is_initial")
            ax.scatter(_number(recoveries, "after_e")[recovery_mask],
                       _number(recoveries, "after_n")[recovery_mask], s=62,
                       marker="D", facecolors="white", edgecolors=RED, linewidths=1.2, zorder=4)
        if valid.any():
            first, last = points[valid][[0, -1]]
            ax.scatter(*first, marker="^", s=75, color=GREEN, zorder=5)
            ax.scatter(*last, marker="s", s=55, color=BLUE, zorder=5)
        ax.set(xlabel="东 E / m", ylabel="北 N / m")
        ax.set_aspect("equal", adjustable="box")
        ax.autoscale_view()
    axes[0].set_title("全范围：保留所有有效水平估计")
    axes[1].set_title("GPS覆盖区域：查看局部轨迹")
    if gps_finite.any():
        east, north = gps_e[gps_finite], gps_n[gps_finite]
        padding = max(float(np.ptp(east)), float(np.ptp(north)), 10.0) * 0.12
        axes[1].set_xlim(float(east.min()) - padding, float(east.max()) + padding)
        axes[1].set_ylim(float(north.min()) - padding, float(north.max()) + padding)
    else:
        axes[1].text(0.5, 0.5, "没有可用的独立GPS位置", ha="center", transform=axes[1].transAxes)
    handles = [Line2D([], [], color=BLUE, label="EKF：GPS辅助有效"),
               Line2D([], [], color=ORANGE, label="EKF：无有效辅助"),
               Line2D([], [], marker="o", color=GREEN, markerfacecolor="none", linestyle="None", label="独立GPS位置"),
               Line2D([], [], marker="D", color=RED, markerfacecolor="white", linestyle="None", label="恢复后的锚点"),
               Line2D([], [], marker="^", color=GREEN, linestyle="None", label="估计起点"),
               Line2D([], [], marker="s", color=BLUE, linestyle="None", label="估计终点")]
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, 0.045), ncol=3, fontsize=9)
    return _save(fig, directory, "01_horizontal.png", "10:19 水下试验：GPS与EKF水平轨迹",
                 "X=东、Y=北，相对固定地理原点，单位米。重锚前后不连成运动路径；右图是局部放大。GPS点不是独立真值。")


def _position_time(directory, ekf, epochs, recoveries, ugps, metrics):
    fig, axes = plt.subplots(3, 1, figsize=(14, 10), sharex=True)
    _pending_shade(axes, metrics)
    t = _number(ekf, "elapsed_s") / 60.0
    gps = _new_fixes(epochs)
    gps_t = _number(gps, "sample_elapsed_s") / 60.0
    for ax, estimate, measurement, label in (
            (axes[0], "pN", "gps_n", "北 N / m"),
            (axes[1], "pE", "gps_e", "东 E / m")):
        _line(ax, t, _number(ekf, estimate), _flag(ekf, "horizontal_valid"),
              _flag(ekf, "connect"), color=BLUE, label="EKF连续估计")
        ax.scatter(gps_t, _number(gps, measurement), s=14, color=GREEN,
                   alpha=0.85, label="独立GPS观测", zorder=3)
        ax.set_ylabel(label)
        ax.legend(loc="best", ncol=2, fontsize=9)
    age_t = _number(ugps, "elapsed_s") / 60.0
    continuity = _continuity(ugps, max_gap_s=2.5)
    usable = np.ones(len(ugps), dtype=bool)
    _line(axes[2], age_t, _age(ugps, "rx_age_ms"), usable, continuity,
          color=GREY, label="距最近有效GPS")
    _line(axes[2], age_t, _age(ugps, "fuse_age_ms"), usable, continuity,
          color=ORANGE, label="距最近成功融合", linewidth=1.6)
    axes[2].axhline(5.0, color=RED, linestyle="--", linewidth=1, label="5秒失辅门限")
    axes[2].set(xlabel="板端启动后时间 / min", ylabel="样本/融合年龄 / s")
    axes[2].legend(loc="best", ncol=3, fontsize=9)
    if len(recoveries):
        for value in _number(recoveries, "elapsed_s") / 60.0:
            if np.isfinite(value):
                for ax in axes:
                    ax.axvline(value, color=RED, alpha=0.35, linewidth=0.8, linestyle=":")
    return _save(fig, directory, "02_position_time.png", "10:19 水下试验：位置随时间变化与GPS间断",
                 "GPS点按独立历元绘制。淡橙色为短信准备区间，红色竖线为建原点/恢复；年龄曲线来自UGPS同一快照。")


def _depth_attitude(directory, ekf):
    fig, axes = plt.subplots(4, 1, figsize=(14, 12), sharex=True)
    t = _number(ekf, "elapsed_s") / 60.0
    connected = _continuity(ekf)
    valid = _flag(ekf, "ekf_valid")
    _line(axes[0], t, _number(ekf, "depth"), valid, connected,
          color=BLUE, label="EKF估计深度")
    accepts, rejects = _number(ekf, "accD"), _number(ekf, "rejD")
    # 只有深度更新计数变化才画一次观测；零占位不作实测水深。
    new_depth = np.zeros(len(ekf), dtype=bool)
    if len(ekf) > 1:
        new_depth[1:] = (np.diff(accepts) > 0) | (np.diff(rejects) > 0)
    axes[0].scatter(t[new_depth], _number(ekf, "dmeas")[new_depth],
                    s=10, color=GREEN, label="压力计深度观测（有更新时）")
    axes[0].set_ylabel("深度 / m（向下为正）")
    axes[0].invert_yaxis()
    axes[0].legend(loc="best", fontsize=9)
    for column, color, label in (("accD", GREEN, "累计接受"), ("rejD", RED, "累计拒绝")):
        _line(axes[1], t, _number(ekf, column), np.ones(len(ekf), dtype=bool),
              connected, color=color, label=label)
    axes[1].set_ylabel("深度更新计数")
    axes[1].legend(loc="best", ncol=2, fontsize=9)
    if len(ekf) and np.nanmax(accepts, initial=0) == 0 and np.nanmax(rejects, initial=0) == 0:
        axes[1].text(0.5, 0.65, "全段接受=0、拒绝=0：没有看到深度观测更新",
                     ha="center", color=RED, transform=axes[1].transAxes)
    for column, color, label in (("pitch_deg", BLUE, "Pitch俯仰"), ("roll_deg", ORANGE, "Roll横滚")):
        _line(axes[2], t, _number(ekf, column), valid, connected, color=color, label=label)
    axes[2].set_ylabel("姿态 / °")
    axes[2].legend(loc="best", ncol=2, fontsize=9)
    _line(axes[3], t, _number(ekf, "imuhz"), np.ones(len(ekf), dtype=bool),
          connected, color=GREY, label="板端上报IMU输入频率")
    axes[3].set(xlabel="板端启动后时间 / min", ylabel="IMU输入 / Hz")
    axes[3].legend(loc="best", fontsize=9)
    return _save(fig, directory, "03_depth_attitude.png", "10:19 水下试验：深度更新、姿态与IMU输入",
                 "EKF深度是滤波器输出，不能直接当作实测水深。压力观测与IMU参考点存在安装杆臂差异，图中观测保留传感器参考点。")


def _barometer(directory, ekf):
    fig, axes = plt.subplots(4, 1, figsize=(14, 12), sharex=True)
    # 保留全部独立样本（包括坏样本）再切线，避免删坏样本后跨过缺口连线。
    independent = ekf.loc[_flag(ekf, "baro_new")].copy()
    t = _number(independent, "elapsed_s") / 60.0
    usable = _flag(independent, "baro_usable")
    connected = _continuity(independent, max_gap_s=1.0)
    for column, color, label in (("imu_baro_pressure", BLUE, "pressure"),
                                  ("imu_baro_pressure_contrast", ORANGE, "pressure_contrast（参考气压）")):
        _line(axes[0], t, _number(independent, column), usable, connected,
              color=color, label=label)
    axes[0].set_ylabel("气压原值")
    axes[0].legend(loc="best", ncol=2, fontsize=9)
    pressure_delta = (_number(independent, "imu_baro_pressure") -
                      _number(independent, "imu_baro_pressure_contrast"))
    _line(axes[1], t, pressure_delta, usable, connected,
          color=RED, label="pressure − pressure_contrast")
    axes[1].axhline(0.0, color=GREY, linewidth=0.8, linestyle="--")
    axes[1].set_ylabel("气压原值差")
    axes[1].legend(loc="best", fontsize=9)
    _line(axes[2], t, _number(independent, "imu_baro_temperature"), usable, connected,
          color=GREEN, label="temperature")
    axes[2].set_ylabel("温度原值")
    axes[2].legend(loc="best", fontsize=9)
    _line(axes[3], t, _number(independent, "imu_baro_height"), usable, connected,
          color=GREY, label="height")
    axes[3].set(xlabel="板端启动后时间 / min", ylabel="高度原值")
    axes[3].legend(loc="best", fontsize=9)
    if not usable.any():
        axes[0].text(0.5, 0.5, "没有有效且新鲜的独立气压样本", ha="center", transform=axes[0].transAxes)
    return _save(fig, directory, "04_imu_baro.png", "10:19 水下试验：IMU内置气压计",
                 "按气压专属序号去重，仅画有效且年龄≤1秒的样本；保留设备原始数值/单位。IMU气压高度不等于水压深度。")


def _gps_quality(directory, epochs, metrics):
    fig, axes = plt.subplots(3, 1, figsize=(14, 10), sharex=True)
    _pending_shade(axes, metrics)
    fixes = _new_fixes(epochs)
    sample_t = _number(fixes, "sample_elapsed_s") / 60.0
    age, difference = _number(fixes, "pair_age_ms"), _number(fixes, "delta_h_m")
    paired = np.isfinite(age) & (age >= 0) & (age <= 1500) & np.isfinite(difference)
    axes[0].scatter(_number(fixes, "pair_elapsed_s")[paired] / 60.0,
                    difference[paired], s=15, color=BLUE, alpha=0.8,
                    label="同样本配对：水平差的模长")
    axes[0].set_ylabel("更新后估计－GPS / m")
    axes[0].legend(loc="best", ncol=2, fontsize=9)
    nis = _number(fixes, "nis")
    nis_valid = np.isfinite(nis) & (nis >= 0)
    axes[1].scatter(sample_t[nis_valid], nis[nis_valid], s=15,
                    color=GREEN, alpha=0.8, label="有效的更新前NIS")
    axes[1].axhline(9.21034, color=RED, linestyle="--", linewidth=1,
                   label="普通位置更新门限 9.21034")
    axes[1].set_yscale("symlog", linthresh=1.0)
    axes[1].set_ylim(bottom=0)
    axes[1].set_ylabel("NIS（低值线性/高值对数）")
    axes[1].legend(loc="best", ncol=2, fontsize=9)
    intervals = _number(fixes, "interval_s")
    interval_valid = np.isfinite(intervals) & (intervals > 0)
    axes[2].vlines(sample_t[interval_valid], 0, intervals[interval_valid],
                   color=GREY, alpha=0.6, linewidth=0.8)
    axes[2].scatter(sample_t[interval_valid], intervals[interval_valid],
                    s=15, color=GREY, label="相邻独立有效GPS间隔")
    axes[2].axhline(2.0, color=GREEN, linewidth=1, linestyle="--", label="2秒参考线")
    axes[2].set(xlabel="板端启动后时间 / min", ylabel="有效GPS间隔 / s")
    axes[2].legend(loc="best", ncol=2, fontsize=9)
    return _save(fig, directory, "05_gps_quality.png", "10:19 水下试验：GPS采纳时的差异、创新与更新间隔",
                 "上图是同样本后验/传播后差异，不是绝对精度；NIS是更新前创新检验，拒绝后仍可能受控恢复。淡橙色为短信准备区间。")


def create_plots(output_dir, ekf, epochs, recoveries, ugps, metrics):
    """输出五张PNG，返回供HTML报告使用的相对文件名、标题与图注。"""
    configure_plot_style()
    directory = Path(output_dir) / "figures"
    directory.mkdir(parents=True, exist_ok=True)
    return [_horizontal(directory, ekf, epochs, recoveries),
            _position_time(directory, ekf, epochs, recoveries, ugps, metrics),
            _depth_attitude(directory, ekf),
            _barometer(directory, ekf),
            _gps_quality(directory, epochs, metrics)]
