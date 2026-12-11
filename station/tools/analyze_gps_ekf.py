#!/usr/bin/env python3
"""将一次实验的 GPS、EKF、IMU 气压整理为同历元对照表与离线图表。

只读原始实验目录；按板端时间分析，不把缓存GPS当作新定位，不计算绝对定位精度。
示例：python -B station/tools/analyze_gps_ekf.py <实验目录> --output-dir <分析目录>
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import html
import json
from pathlib import Path
import sys

import numpy as np
import pandas as pd

STATION = Path(__file__).resolve().parents[1]
if str(STATION) not in sys.path:
    sys.path.insert(0, str(STATION))
from ekf_telemetry import EKF_BARO_VALUE_FIELDS, ekf_baro_invalid_fields
from gps_telemetry import UGPS_RECOVERY_NAMES, UGPS_INT_FIELDS, ugps_invalid_fields

UNKNOWN_AGE = 0xFFFFFFFF


def integer(value, default=0):
    """缺值/非整数保持未知；pandas因另一行缺值提升float类型时恢复整数。"""
    if value is None or not isinstance(value, (int, float)) or not np.isfinite(value) or int(value) != value:
        return default
    return int(value)


def gps_integers(row):
    row = dict(row)
    for name in UGPS_INT_FIELDS:
        if name in row:
            row[name] = integer(row[name], None)
    return row


def numeric(frame, name, default=np.nan):
    """缺列保持未知，只有位标志等明确场景才由调用方指定0。"""
    if name not in frame:
        return pd.Series(default, index=frame.index, dtype=float)
    return pd.to_numeric(frame[name], errors="coerce")


def read_topic(path: Path):
    """从记录器已有解析结果读取；保留坏帧数，先分板时段再去重。"""
    audit = dict(file=path.name, records=0, invalid=0, duplicates=0, boot_segments=0)
    if not path.is_file():
        audit["missing"] = True
        return pd.DataFrame(), audit
    rows = []
    boot = 0
    previous = None
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for index, raw in enumerate(csv.DictReader(stream), 2):
            audit["records"] += 1
            try:
                data = json.loads(raw.get("row_json", "null"))
            except (ValueError, TypeError):
                data = None
            if not isinstance(data, dict) or not isinstance(data.get("t_ms"), (int, float)):
                audit["invalid"] += 1
                continue
            tick = data["t_ms"]
            # 单条流保持记录顺序；回退段绝不先排序后拼成同一条轨迹。
            if previous is not None and tick < previous:
                boot += 1
            previous = tick
            data.update(boot_id=boot, source_line=index, host_iso=raw.get("host_iso", ""),
                        event_id=int(raw.get("event_id") or 0), t_ns=int(raw.get("t_ns") or 0))
            rows.append(data)
    frame = pd.DataFrame(rows)
    if frame.empty:
        return frame, audit
    keys = ["boot_id", "t_ms"] + (["seq"] if "seq" in frame else [])
    audit["duplicates"] = int(frame.duplicated(keys).sum())
    frame = frame.drop_duplicates(keys, keep="first").reset_index(drop=True)
    audit["boot_segments"] = int(frame.boot_id.nunique())
    frame["elapsed_s"] = frame.t_ms / 1000.0
    # 未知年龄不允许变成42亿毫秒曲线或参与统计。
    for name in frame.columns:
        if name.endswith("age_ms"):
            frame[name] = numeric(frame, name).replace(UNKNOWN_AGE, np.nan)
    return frame, audit


def prepare_ekf(frame: pd.DataFrame):
    """有效性逐通道判断；气压不依赖EKF姿态有效位。"""
    frame = frame.copy()
    if "boot_id" not in frame:
        frame["boot_id"] = 0
    frame["elapsed_s"] = numeric(frame, "t_ms") / 1000.0
    flags = numeric(frame, "gps_flags", 0).fillna(0).astype(np.int64)
    fl = numeric(frame, "fl", 0).fillna(0).astype(np.int64)
    frame["ekf_valid"] = (numeric(frame, "status") == 4) & ((fl & 2) != 0)
    frame["horizontal_valid"] = (frame.ekf_valid & ((flags & 3) == 3)
        & (numeric(frame, "gps_origin_id") > 0)
        & np.isfinite(numeric(frame, "pN")) & np.isfinite(numeric(frame, "pE")))
    frame["aiding"] = (frame.horizontal_valid & ((flags & 4) != 0)
        & numeric(frame, "gps_state").isin([1, 2])
        & numeric(frame, "gps_fuse_age_ms").between(0, 5000))
    frame["connect"] = (frame.horizontal_valid & frame.horizontal_valid.shift(fill_value=False)
        & (frame.boot_id == frame.boot_id.shift())
        & (numeric(frame, "gps_origin_id") == numeric(frame, "gps_origin_id").shift())
        & numeric(frame, "t_ms").diff().between(0, 500))
    values = []
    for row in frame.to_dict("records"):
        # 复用站端现有气压质量规则，零高度/零温度仍是合法值。
        invalid = ekf_baro_invalid_fields(row)
        age = row.get("imu_baro_age_ms")
        values.append(row.get("imu_baro_valid") == 1 and pd.notna(age)
                      and 0 <= age <= 1000
                      and all(name not in invalid and pd.notna(row.get(name))
                              for name in EKF_BARO_VALUE_FIELDS))
    frame["baro_usable"] = values
    seq = numeric(frame, "imu_baro_seq")
    frame["baro_new"] = (seq > 0) & ~pd.DataFrame({"boot": frame.boot_id, "seq": seq}).duplicated()
    return frame


def build_epochs(gps: pd.DataFrame, ekf: pd.DataFrame):
    """UGPS给独立UTC和接收时刻；UGEKF只按相同样本/原点配对，不做近邻猜测。"""
    if gps.empty:
        raise ValueError("需要 telemetry_ugps.csv 中的定位历元，不能把UGE KF重复缓存当定位频率")
    first = gps[numeric(gps, "sample_seq") > 0].drop_duplicates(["boot_id", "sample_seq"])
    candidates = {}
    for row in ekf.to_dict("records"):
        flags = integer(row.get("gps_flags"))
        age = row.get("gps_rx_age_ms", np.nan)
        if not row["horizontal_valid"] or not flags & 32 or not pd.notna(age) or not 0 <= age <= 1500:
            continue
        if not all(pd.notna(row.get(k)) and np.isfinite(row[k]) for k in ("gps_n", "gps_e")):
            continue
        key = (row["boot_id"], row.get("gps_origin_id"), row.get("gps_sample_seq"))
        candidates.setdefault(key, row)
    rows = []
    for row in first.to_dict("records"):
        row = gps_integers(row)
        flags = integer(row.get("flags"))
        invalid = ugps_invalid_fields(row)
        gps_valid = (flags & 33) == 33 and all(
            k not in invalid and pd.notna(row.get(k)) for k in ("lat_e7", "lon_e7", "meas_n_mm", "meas_e_mm"))
        age = row.get("rx_age_ms", np.nan)
        # NO_FIX仅改UTC/seq，不刷新last_rx_us；其rx_age指向上次有效fix，不能反推本次到达。
        received = row["t_ms"] - age if gps_valid and pd.notna(age) and 0 <= age <= row["t_ms"] else np.nan
        result = dict(boot_id=row["boot_id"], sample_seq=row["sample_seq"],
            utc_date=row.get("utc_date"), utc_ms=row.get("utc_ms"), host_iso=row.get("host_iso", ""),
            diag_elapsed_s=row["t_ms"] / 1000.0, sample_elapsed_s=received / 1000.0,
            origin_id=row.get("origin_id"), gps_valid=bool(gps_valid), flags=flags,
            state=row.get("state"), reason=row.get("reason"), rx_age_ms=age,
            gps_lat_deg=row.get("lat_e7", np.nan) / 1e7 if gps_valid else np.nan,
            gps_lon_deg=row.get("lon_e7", np.nan) / 1e7 if gps_valid else np.nan,
            gps_n=row.get("meas_n_mm", np.nan) / 1000.0 if gps_valid else np.nan,
            gps_e=row.get("meas_e_mm", np.nan) / 1000.0 if gps_valid else np.nan,
            nis=row.get("nis_milli", np.nan) / 1000.0 if flags & 64 else np.nan,
            accept_count=row.get("accept_count"), reject_count=row.get("reject_count"),
            reset_count=row.get("reset_count"), pair_elapsed_s=np.nan, pair_age_ms=np.nan,
            ekf_n=np.nan, ekf_e=np.nan, delta_n=np.nan, delta_e=np.nan, delta_h_m=np.nan)
        pair = candidates.get((row["boot_id"], row.get("origin_id"), row["sample_seq"]))
        if gps_valid and pair and abs(pair["gps_n"] - result["gps_n"]) <= .002 and abs(pair["gps_e"] - result["gps_e"]) <= .002:
            dn, de = pair["pN"] - pair["gps_n"], pair["pE"] - pair["gps_e"]
            result.update(pair_elapsed_s=pair["t_ms"] / 1000.0, pair_age_ms=pair["gps_rx_age_ms"],
                          ekf_n=pair["pN"], ekf_e=pair["pE"], delta_n=dn, delta_e=de,
                          delta_h_m=float(np.hypot(dn, de)))
        rows.append(result)
    out = pd.DataFrame(rows)
    if out.empty:
        return out
    out["epoch_new"] = ~out.duplicated(["boot_id", "utc_date", "utc_ms"])
    out["interval_s"] = np.nan
    selected = out.gps_valid & out.epoch_new
    out.loc[selected, "interval_s"] = out.loc[selected].groupby("boot_id").sample_elapsed_s.diff()
    out["utc_interval_s"] = np.nan
    utc = pd.to_datetime(out.utc_date.astype(str), format="%Y%m%d", errors="coerce", utc=True)
    out["gps_utc"] = (utc + pd.to_timedelta(out.utc_ms, unit="ms")).astype(str)
    # 日期参与UTC间隔计算，不能在午夜把86400秒回退当重启。
    absolute = pd.Series((utc.astype("int64") / 1e9) + out.utc_ms / 1000, index=out.index)
    out.loc[selected, "utc_interval_s"] = absolute[selected].groupby(out.loc[selected, "boot_id"]).diff()
    return out


def build_recoveries(gps: pd.DataFrame):
    """恢复计数变化才生成事件；逐位检查恢复向量有效性。"""
    rows = []
    previous = {}
    for row in gps.to_dict("records"):
        row = gps_integers(row)
        boot = row["boot_id"]
        count = integer(row.get("reset_count"))
        delta = count - previous.get(boot, 0)
        previous[boot] = count
        if delta <= 0 or not integer(row.get("flags")) & 1024:
            continue
        mask = integer(row.get("reset_valid_mask"))
        age = row.get("reset_age_ms", np.nan)
        t = row["t_ms"] - age if pd.notna(age) and 0 <= age <= row["t_ms"] else row["t_ms"]
        event = dict(boot_id=boot, t_ms=t, elapsed_s=t / 1000.0,
            diagnostic_t_ms=row["t_ms"], host_iso=row.get("host_iso", ""),
            origin_id=row.get("origin_id"), sample_seq=row.get("sample_seq"),
            reset_count=count, observed_count_delta=delta, recovery_reason=row.get("recovery_reason"),
            reason_name=UGPS_RECOVERY_NAMES.get(row.get("recovery_reason"), "UNKNOWN"),
            is_initial=row.get("recovery_reason") == 1)
        for name, bit, source in (("before_n", 0, "reset_before_n_mm"), ("before_e", 1, "reset_before_e_mm"),
                                  ("after_n", 4, "reset_after_n_mm"), ("after_e", 5, "reset_after_e_mm"),
                                  ("before_vn", 2, "reset_before_vn_mmps"), ("before_ve", 3, "reset_before_ve_mmps")):
            event[name] = row[source] / 1000.0 if mask & (1 << bit) and row.get(source) is not None else np.nan
        event["correction_m"] = float(np.hypot(event["after_n"] - event["before_n"], event["after_e"] - event["before_e"]))
        event["before_speed_mps"] = float(np.hypot(event["before_vn"], event["before_ve"]))
        rows.append(event)
    return pd.DataFrame(rows, columns=["boot_id", "t_ms", "elapsed_s", "diagnostic_t_ms", "host_iso",
        "origin_id", "sample_seq", "reset_count", "observed_count_delta", "recovery_reason", "reason_name",
        "is_initial", "before_n", "before_e", "after_n", "after_e", "correction_m", "before_vn", "before_ve", "before_speed_mps"])


def rdss_timing(rdss):
    """首次观察到的准备区间/超时事件；不冒充原始AT命令收发时刻。"""
    intervals, timeouts = [], []
    if rdss.empty:
        return intervals, timeouts
    for boot, group in rdss.groupby("boot_id", sort=False):
        start = None
        previous_timeouts = 0
        for row in group.to_dict("records"):
            time = row["elapsed_s"]
            if row.get("pending") == 1 and start is None:
                start = time
            elif row.get("pending") == 0 and start is not None:
                intervals.append(dict(boot_id=int(boot), start_s=start, end_s=time))
                start = None
            count = integer(row.get("timeout_count"))
            if count > previous_timeouts:
                timeouts.append(time)
            previous_timeouts = count
        if start is not None:
            intervals.append(dict(boot_id=int(boot), start_s=start, end_s=group.elapsed_s.iloc[-1]))
    return intervals, timeouts


def stats(values):
    arr = pd.to_numeric(pd.Series(values), errors="coerce").to_numpy(dtype=float)
    arr = arr[np.isfinite(arr)]
    return dict(count=len(arr), min=float(np.min(arr)), median=float(np.median(arr)),
                p95=float(np.percentile(arr, 95)), max=float(np.max(arr))) if len(arr) else dict(count=0)


def counter_increment(frame, name):
    if frame.empty or name not in frame:
        return 0
    return int(sum(max(0, group[name].iloc[-1] - group[name].iloc[0]) for _, group in frame.groupby("boot_id")))


def make_summary(session, audit, ekf, gps, epochs, recoveries, io, rdss):
    fixes = epochs[epochs.gps_valid & epochs.epoch_new]
    paired = fixes[fixes.delta_h_m.notna()]
    intervals = fixes.interval_s.dropna()
    baro = ekf[ekf.baro_new & ekf.baro_usable]
    # 单次会话用板端观测区间；不把停止按钮晚按的时间算GPS失锁。
    duration = float((ekf.t_ms.iloc[-1] - ekf.t_ms.iloc[0]) / 1000)
    raw_present = any(session.glob("telemetry_ugraw*.csv"))
    result = dict(session=session.name, duration_s=duration, input_audit=audit,
        raw_gnss_available=raw_present, boot_segments=int(ekf.boot_id.nunique()),
        host_first=ekf.host_iso.iloc[0], host_last=ekf.host_iso.iloc[-1],
        gps_observed_epochs=len(epochs[epochs.epoch_new]), gps_valid_epochs=len(fixes),
        gps_no_fix_epochs=int((epochs.epoch_new & ~epochs.gps_valid).sum()),
        gps_interval_s=stats(intervals), gps_utc_interval_s=stats(fixes.utc_interval_s),
        gps_interval_over_5s=int((intervals > 5).sum()),
        gps_observed_mean_hz=float(len(intervals) / intervals.sum()) if len(intervals) and intervals.sum() > 0 else None,
        gps_accept_delta=counter_increment(gps, "accept_count"), gps_reject_delta=counter_increment(gps, "reject_count"),
        gps_reset_delta=counter_increment(gps, "reset_count"), gps_velocity_accept_delta=counter_increment(gps, "vel_accept_count"),
        gps_no_fix_counter_delta=counter_increment(gps, "no_fix_count"),
        recovery_events=int((~recoveries.is_initial).sum()) if not recoveries.empty else 0,
        recovery_correction_m=stats(recoveries.loc[~recoveries.is_initial, "correction_m"]) if not recoveries.empty else stats([]),
        paired_epochs=len(paired), paired_postfit_difference_m=stats(paired.delta_h_m),
        paired_measurement_age_ms=stats(paired.pair_age_ms),
        depth_accept_delta=counter_increment(ekf, "accD"), depth_reject_delta=counter_increment(ekf, "rejD"),
        depth_output_m=stats(ekf.loc[ekf.ekf_valid, "depth"]), depth_last_m=float(ekf.depth.iloc[-1]),
        imuhz=stats(ekf.loc[ekf.ekf_valid, "imuhz"]),
        baro_distinct_usable_samples=len(baro),
        baro_fields={k: stats(baro[k]) for k in EKF_BARO_VALUE_FIELDS if k in baro},
        baro_invalid_or_stale_rows=int((~ekf.baro_usable).sum()),
        origin_ids=sorted(int(v) for v in numeric(gps, "origin_id").dropna().unique() if v > 0),
        io={k: stats(numeric(io, k)).get("max") for k in ("uart_drop", "max_gnss_wait_ms", "max_rx_task_gap_ms", "ekf_step_max_ms")},
        rdss={k: counter_increment(rdss, k) for k in ("attempt_count", "send_ok_count", "timeout_count", "reject_count")})
    result["baro_observed_interval_s"] = stats(baro.groupby("boot_id").elapsed_s.diff())
    result["baro_age_ms"] = stats(numeric(baro, "imu_baro_age_ms"))
    result["baro_start_end"] = {k: dict(first=float(baro[k].iloc[0]), last=float(baro[k].iloc[-1]),
                                        change=float(baro[k].iloc[-1] - baro[k].iloc[0]))
                                for k in EKF_BARO_VALUE_FIELDS if len(baro) and k in baro}
    correlation = baro.imu_baro_pressure.corr(baro.imu_baro_height) if len(baro) > 1 else np.nan
    result["baro_pressure_height_correlation"] = float(correlation) if pd.notna(correlation) else None
    # baro_seq由板端每个气压帧递增；序号跨度可估计板内平均帧率，区别于10Hz遥测可见率。
    sequence_delta = elapsed = 0
    for _, group in baro.groupby("boot_id"):
        if len(group) < 2:
            continue
        sequence_delta += int(group.imu_baro_seq.iloc[-1] - group.imu_baro_seq.iloc[0])
        sample_ms = group.t_ms - group.imu_baro_age_ms
        elapsed += float(sample_ms.iloc[-1] - sample_ms.iloc[0]) / 1000
    result["baro_seq_estimated_hz"] = sequence_delta / elapsed if elapsed > 0 else None
    result["rdss_pending_intervals"], result["rdss_timeout_events_s"] = rdss_timing(rdss)
    result["gps_long_gaps"] = [dict(boot_id=int(r.boot_id), start_s=float(r.sample_elapsed_s-r.interval_s),
                                    end_s=float(r.sample_elapsed_s), duration_s=float(r.interval_s))
                               for r in fixes[fixes.interval_s > 5].itertuples()]
    result["gps_long_gaps_with_rdss_pending"] = sum(any(
        gap["boot_id"] == pending["boot_id"] and pending["start_s"] < gap["end_s"] and pending["end_s"] > gap["start_s"]
        for pending in result["rdss_pending_intervals"]) for gap in result["gps_long_gaps"])
    return result


def summary_rows(summary):
    """Excel与HTML共用指标，避免报告数字与导出表分叉。"""
    s = summary
    return [
        ("分析时长", round(s["duration_s"], 3), "秒", "有效EKF遥测的板端时间跨度"),
        ("观测到的GPS独立历元", s["gps_observed_epochs"], "个", "有效位置和NO_FIX合计；非原始RMC全量"),
        ("有效GPS位置历元", s["gps_valid_epochs"], "个", "去除缓存重复，检查测量和原点有效位"),
        ("无有效位置历元", s["gps_no_fix_epochs"], "个", "本行不使用缓存坐标"),
        ("定位间隔中位数", s["gps_interval_s"].get("median"), "秒", "有效历元：UGPS板时减接收年龄"),
        ("最长有效定位间隔", s["gps_interval_s"].get("max"), "秒", "包含无定位和模式切换等空窗"),
        ("与短信准备重叠的长定位间隔", f'{s["gps_long_gaps_with_rdss_pending"]}/{s["gps_interval_over_5s"]}', "段", "长间隔指>5秒；区间根据首次遥测观察，非原始AT时刻"),
        ("全段观测平均定位频率", s["gps_observed_mean_hz"], "Hz", "有效间隔数量除以时间和，包含空窗"),
        ("GPS位置接受计数增量", s["gps_accept_delta"], "次", "包含成功重锚；不与拒绝计数相加作分母"),
        ("GPS普通更新拒绝计数增量", s["gps_reject_delta"], "次", "同一历元可随后重锚成功"),
        ("首次锚定之后恢复次数", s["recovery_events"], "次", "排除首次建立原点"),
        ("GPS速度接受计数增量", s["gps_velocity_accept_delta"], "次", "区分位置和速度观测"),
        ("新鲜同样本配对数量", s["paired_epochs"], "个", "同boot、原点、sample_seq；UGE KF测量龄≤1500ms"),
        ("配对位置差中位数", s["paired_postfit_difference_m"].get("median"), "m", "后验/传播后EKF减同帧GPS；不是绝对精度"),
        ("配对位置差P95", s["paired_postfit_difference_m"].get("p95"), "m", "同上"),
        ("深度接受/拒绝计数增量", f'{s["depth_accept_delta"]}/{s["depth_reject_delta"]}', "次", "两者均0表明没有完成深度更新"),
        ("末帧EKF深度输出", s["depth_last_m"], "m", "没有深度更新时不能作为实际水深"),
        ("UART7累计丢字节最大值", s["io"].get("uart_drop"), "byte", "板内计数，与PC日志丢记录分开"),
        ("最大GPS串口等待", s["io"].get("max_gnss_wait_ms"), "ms", "累计板内诊断最大值"),
        ("IMU气压独立有效样本", s["baro_distinct_usable_samples"], "个", "按baro_seq去重，四值可用且年龄≤1000ms"),
        ("板内气压平均帧率估计", s["baro_seq_estimated_hz"], "Hz", "按气压seq跨度/时间跨度；不同于被10Hz遥测看见的样本数"),
    ]


FIELD_NOTES = [
    ("sample_elapsed_s", "有效GPS：UGPS.t_ms-rx_age_ms；NO_FIX留空，因为其rx_age仍指上次有效fix"),
    ("diag_elapsed_s / pair_elapsed_s", "板启动秒；前者UGPS快照时间，后者UGE KF构帧时间，均非PC接收时间"),
    ("gps_utc", "天线位置历元UTC；与本地北京时间相差8小时，不直接当MCU接收时间"),
    ("gps_n / gps_e", "GPS相位中心相对固定原点的北/东米；非经纬度"),
    ("ekf_n / ekf_e", "同样本第一条新鲜UGE KF的IMU北/东位置；当前配置GPS杆臂为0"),
    ("delta_n / delta_e / delta_h_m", "EKF减同帧缓存GPS；滤波器已使用GPS，差值小不能证明绝对定位精度"),
    ("pair_age_ms", "配对帧中GPS测量年龄；不是计算出的滤波器延迟"),
    ("nis", "UGPS上报的创新检验量，仅有效位允许时保留；与后验差值不同"),
    ("epoch_new", "同板时段内首次看到该UTC，重复UTC不增加定位频率统计"),
    ("recovery_events", "重锚前后是滤波器状态修正，不是机器人瞬间移动"),
    ("IMU气压字段", "pressure/pressure_contrast/temperature/height保持设备原值，单位未核定，不转成水深"),
    ("气压采样频率", "本表是被遥测观测到的不同baro_seq，不能据此替代传感器完整采样频率"),
    ("数据边界", "本次用户确认下水；无已知真实轨迹，不做静态散布或绝对精度结论；无UGRAW不审计原始校验"),
]


def write_workbook(path, summary, epochs, recoveries, ekf, gps, io):
    columns = ["boot_id", "seq", "t_ms", "elapsed_s", "host_iso", "status", "fl", "pN", "pE", "depth",
               "dmeas", "accD", "rejD", "dreset", "vN", "vE", "vD", "roll_deg", "pitch_deg", "yaw_deg", "imuhz",
               "gps_sample_seq", "gps_flags", "gps_state", "gps_n", "gps_e", "gps_rx_age_ms", "gps_fuse_age_ms",
               "horizontal_valid", "aiding"]
    baro_cols = ["boot_id", "elapsed_s", "host_iso", "imu_baro_seq", *EKF_BARO_VALUE_FIELDS,
                 "imu_baro_valid", "imu_baro_age_ms", "baro_usable"]
    with pd.ExcelWriter(path, engine="openpyxl") as writer:
        tables = {
            "结论与指标": pd.DataFrame(summary_rows(summary), columns=["指标", "数值", "单位", "含义"]),
            "GPS_EKF逐历元": epochs,
            "重锚事件": recoveries,
            "EKF连续序列": ekf[[k for k in columns if k in ekf]],
            "IMU气压独立样本": ekf.loc[ekf.baro_new, [k for k in baro_cols if k in ekf]],
            "GPS诊断序列": gps.drop(columns=["t_ns"], errors="ignore"),
            "串口诊断": io.drop(columns=["t_ns"], errors="ignore"),
            "短信准备区间": pd.DataFrame(summary["rdss_pending_intervals"]),
            "GPS长间隔": pd.DataFrame(summary["gps_long_gaps"]),
            "数据检查": pd.DataFrame(summary["input_audit"]),
            "字段说明": pd.DataFrame(FIELD_NOTES, columns=["字段", "说明"]),
        }
        from openpyxl.styles import Font, PatternFill
        for name, table in tables.items():
            table.to_excel(writer, sheet_name=name, index=False)
            sheet = writer.sheets[name]
            sheet.freeze_panes = "A2"
            sheet.auto_filter.ref = sheet.dimensions
            for cell in sheet[1]:
                cell.font = Font(color="FFFFFF", bold=True)
                cell.fill = PatternFill("solid", fgColor="214761")
                sheet.column_dimensions[cell.column_letter].width = min(28, max(15, len(str(cell.value)) + 2))
            if name in ("字段说明", "结论与指标"):
                sheet.column_dimensions["A"].width = 32
                sheet.column_dimensions["D" if name == "结论与指标" else "B"].width = 90


def write_report(path, summary, figures, recoveries):
    metric_table = pd.DataFrame(summary_rows(summary), columns=["指标", "数值", "单位", "含义"])
    figure_html = "".join(f'<figure><h2>{html.escape(item["title"])}</h2><img src="{html.escape(item["name"])}">'
                         f'<figcaption>{html.escape(item["caption"])}</figcaption></figure>' for item in figures)
    no_depth = summary["depth_accept_delta"] == summary["depth_reject_delta"] == 0
    warning = ('深度接受和拒绝计数均未增长：本段没有完成深度观测更新，EKF深度曲线不能解释为实际水深。'
               if no_depth else '深度通道存在更新；仍需结合压力测量、创新及现场深度核对。')
    lessons = [
        f'观测到{summary["gps_valid_epochs"]}个有效GPS历元，位置接受计数增加{summary["gps_accept_delta"]}，'
        f'首次建原点后发生{summary["recovery_events"]}次水平重锚。说明GPS修正通路工作；重锚是状态修正，不是实际位移或上浮次数。',
        f'{summary["gps_interval_over_5s"]}段超过5秒的有效定位间隔中，{summary["gps_long_gaps_with_rdss_pending"]}段与短信准备区间重叠；'
        f'实际短信发送尝试计数增加{summary["rdss"].get("attempt_count", 0)}。应优先检查准备调度对定位可用时间的占用。',
        warning + (' 下一步核对压力驱动、零点和投喂状态，不能只调深度NIS门限。' if no_depth else ''),
        '无已知真实轨迹，EKF又已经使用这些GPS观测，因此同帧位置差只用于判断更新后的一致性，不是定位精度。',
    ]
    if summary["baro_start_end"]:
        changes = summary["baro_start_end"]
        lessons.append(f'IMU气压有{summary["baro_distinct_usable_samples"]}条遥测可见独立有效样本，'
            f'压力原值变化{changes["imu_baro_pressure"]["change"]:.3f}，温度原值变化{changes["imu_baro_temperature"]["change"]:+.3f}。'
            '气压高度与压力密切相关，不能作为独立水深观测；空气静置暖机对照可帮助区分温度/环境影响。')
    lessons_html = "".join(f"<li>{html.escape(value)}</li>" for value in lessons)
    notes = "".join(f"<li>{html.escape(note)}</li>" for _, note in FIELD_NOTES)
    reset_table = recoveries[["elapsed_s", "reason_name", "before_n", "before_e", "after_n", "after_e", "correction_m"]]
    path.write_text(f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>GPS / EKF 下水实验分析</title>
<style>body{{font:16px/1.7 "Microsoft YaHei",sans-serif;background:#f4f6f8;color:#183041;margin:0}}main{{max-width:1120px;margin:auto;padding:32px}}h1{{font-size:29px}}h2{{font-size:21px}}figure,section{{background:white;padding:24px;margin:24px 0;border-radius:10px}}img{{width:100%;height:auto}}table{{border-collapse:collapse;width:100%;font-size:14px}}td,th{{border:1px solid #dce3e8;padding:8px;text-align:left}}th{{background:#e8eff5}}.alert{{background:#fff1e8;border-left:5px solid #c45b27;padding:16px}}a{{color:#087a99}}figcaption{{color:#52616b}}@media print{{body{{background:white}}main{{padding:0}}figure{{break-inside:avoid}}}}</style>
<main><h1>GPS、EKF 与 IMU 气压：下水实验分析</h1>
<p>{html.escape(summary["session"])}<br>遥测记录：{html.escape(summary["host_first"])} 至 {html.escape(summary["host_last"])}</p>
<p><a href="comparison.xlsx">打开 GPS/EKF 同历元对照表（Excel）</a> · <a href="summary.json">完整统计与来源校验</a></p>
<p class="alert">{warning}</p><p>{html.escape(summary["interpretation"]["test_condition"])}。数据表使用板端启动后秒，图中换算为分钟；XY使用固定原点北/东米，GPS点只画独立有效历元。</p>
<section><h2>实验启示与下一步</h2><ol>{lessons_html}</ol></section>
<section><h2>关键指标</h2>{metric_table.to_html(index=False, border=0, float_format=lambda x: f"{x:.3f}")}</section>
{figure_html}<section><h2>水平重锚事件</h2><p>FIRST_FIX是首次锚定；其余是已有原点上的状态修正。箭头长度不是机器人位移。</p>{reset_table.to_html(index=False, border=0, float_format=lambda x: f"{x:.3f}")}</section>
<section><h2>数据解释</h2><ul>{notes}</ul><p>原始日志保持不变。没有UGRAW时，仅能统计遥测观测到的GPS历元，不能检查原始RMC校验或确认每次空窗的物理原因。</p></section></main></html>''', encoding="utf-8")


def analyze(session: Path, output_dir: Path, condition="现场工况未提供，不做静态精度分析"):
    session, output_dir = session.resolve(), output_dir.resolve()
    if output_dir == session or session in output_dir.parents:
        raise ValueError("输出目录必须放在原始实验目录之外")
    topics, audit = {}, []
    for name in ("ugekf", "ugps", "ugio", "ugrds"):
        topics[name], check = read_topic(session / f"telemetry_{name}.csv")
        audit.append(check)
    if topics["ugekf"].empty:
        raise ValueError("没有可解析的EKF数据")
    ekf = prepare_ekf(topics["ugekf"])
    gps, io, rdss = (topics[name] for name in ("ugps", "ugio", "ugrds"))
    epochs = build_epochs(gps, ekf)
    if epochs.empty:
        raise ValueError("这段没有可比较的GPS历元")
    if ekf.boot_id.nunique() != 1 or gps.boot_id.nunique() != 1 or len(set(gps.loc[gps.origin_id > 0, "origin_id"])) > 1:
        raise ValueError("当前报告使用单一板时段和地理原点；请先按复位/原点变化拆分实验，避免叠加不同坐标系")
    recoveries = build_recoveries(gps)
    # 禁止把瞬时状态重置画成连续运动；每个重锚后第一条EKF线段断开。
    for row in recoveries.to_dict("records"):
        selected = ekf.index[(ekf.boot_id == row["boot_id"]) & (ekf.t_ms >= row["t_ms"])]
        if len(selected):
            ekf.loc[selected[0], "connect"] = False
    summary = make_summary(session, audit, ekf, gps, epochs, recoveries, io, rdss)
    summary["recorder"] = json.loads((session / "session.json").read_text(encoding="utf-8-sig"))
    summary["sources"] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                           for p in [session / "session.json", *(session / f"telemetry_{name}.csv" for name in topics)] if p.is_file()}
    summary["interpretation"] = dict(test_condition=condition,
        pairing="同boot/origin/sample_seq的第一条新鲜UGE KF；差值为更新后/传播后的估计减同帧观测",
        pressure_units="IMU四值保持设备原始单位；与外接水压深度计分开")
    output_dir.mkdir(parents=True, exist_ok=True)
    from gps_ekf_plots import create_plots
    figures = create_plots(output_dir, ekf, epochs, recoveries, gps, summary)
    write_workbook(output_dir / "comparison.xlsx", summary, epochs, recoveries, ekf, gps, io)
    (output_dir / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    write_report(output_dir / "report.html", summary, figures, recoveries)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--condition", default="现场工况未提供，不做静态精度分析", help="用户提供的实际实验工况，原文写入结果")
    args = parser.parse_args()
    summary = analyze(args.session, args.output_dir, args.condition)
    print(json.dumps({k: summary[k] for k in ("session", "gps_valid_epochs", "paired_epochs", "recovery_events",
          "depth_accept_delta", "baro_distinct_usable_samples")}, ensure_ascii=False))
    print(args.output_dir.resolve() / "report.html")


if __name__ == "__main__":
    main()
