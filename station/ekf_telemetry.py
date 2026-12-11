"""EKF 遥测的公共协议和显示；各记录入口共用字段顺序。"""

import math

try:
    from .gps_telemetry import UGPS_STATE_NAMES, UGPS_UNKNOWN_AGE, ugps_invalid_fields
except ImportError:
    from gps_telemetry import UGPS_STATE_NAMES, UGPS_UNKNOWN_AGE, ugps_invalid_fields


EKF_BASE_FIELDS = [
    "seq", "t_ms", "status", "fl", "roll_deg", "pitch_deg", "yaw_deg",
    "pN", "pE", "depth", "vN", "vE", "vD", "bgx", "bgy", "bgz",
    "bax", "bay", "baz", "Ppos", "Pvel", "Patt", "nisD", "accD", "rejD",
    "dstreak", "dreset", "dmeas", "dt", "imuhz", "tlast",
]
EKF_ACK_FIELDS = ["cal_crc", "cal_valid"]
# ACK 仍在第 32/33 字段；GPS 只能追加，不能改变已有日志/标定工具的索引。
EKF_GPS_FIELDS = [
    "gps_lat_e7", "gps_lon_e7", "gps_n", "gps_e", "gps_origin_id",
    "gps_origin_lat_e7", "gps_origin_lon_e7", "gps_state", "gps_flags",
    "gps_sample_seq", "gps_rx_age_ms", "gps_fuse_age_ms",
]
EKF_BARO_FIELDS = [
    "imu_baro_height", "imu_baro_temperature", "imu_baro_pressure",
    "imu_baro_pressure_contrast", "imu_baro_seq", "imu_baro_age_ms", "imu_baro_valid",
]
EKF_PRESSURE_FIELDS = [
    "pressure_sensor_type", "pressure_driver_error", "pressure_bar",
    "pressure_sample_seq", "pressure_sample_age_ms", "pressure_valid",
    "pressure_zero_bar", "pressure_zero_samples", "pressure_zero_valid",
    "pressure_status", "pressure_push_count",
]
EKF_BARO_VALUE_FIELDS = EKF_BARO_FIELDS[:4]
_PRESSURE_VALUE_FIELDS = ("pressure_bar", "pressure_zero_bar")
_PRESSURE_INT_LIMITS = {
    "pressure_valid": 1, "pressure_zero_valid": 1, "pressure_status": 7,
}
EKF_EXTENSION_FIELDS = EKF_ACK_FIELDS + EKF_GPS_FIELDS + EKF_BARO_FIELDS + EKF_PRESSURE_FIELDS
EKF_FIELDS = EKF_BASE_FIELDS + EKF_EXTENSION_FIELDS
EKF_FIELD_COUNTS = (31, 33, 45, 52, 63)
EKF_INT_FIELDS = {
    "seq", "t_ms", "status", "fl", "accD", "rejD", "dstreak", "dreset",
    *EKF_ACK_FIELDS, *(name for name in EKF_GPS_FIELDS if name not in ("gps_n", "gps_e")),
    *EKF_BARO_FIELDS[4:],
    *(name for name in EKF_PRESSURE_FIELDS if name not in _PRESSURE_VALUE_FIELDS),
}
EKF_STATUS_NAMES = {0: "UNINIT", 1: "WAIT_BOOT_DELAY", 2: "WAIT_STILL",
                    3: "ALIGNING", 4: "RUNNING", 5: "FAULT"}
_PRESSURE_STATUS_NAMES = {
    0: "等传感器", 1: "等静止对齐", 2: "采零点", 3: "可更新",
    4: "压力过期", 5: "等新IMU", 6: "数值无效", 7: "需水面归零",
}
EKF_CSV_HEADER = (["host_iso", "seq", "t_ms", "status", "status_name",
                   "healthy", "valid", "still", "finite", "aligned"] + EKF_FIELDS[4:])
# 与板端 GnssNavConfig.max_sample_age_ms 对应；遥测到达不能刷新定位年龄。
EKF_GPS_STALE_MS = 1500
# 气压显示时效门限；独立于 EKF 算法与水压深度计融合。
EKF_BARO_STALE_MS = 1000
# 与板端压力桥的压力样本年龄门限一致。
_PRESSURE_MAX_AGE_MS = 600
_GPS_COORDINATES = {
    "gps_lat_e7": 900_000_000, "gps_lon_e7": 1_800_000_000,
    "gps_origin_lat_e7": 900_000_000, "gps_origin_lon_e7": 1_800_000_000,
}


def ekf_parse(line):
    """兼容 31/33/45/52/63 字段，旧帧缺失扩展保留 None。"""
    if not isinstance(line, str) or not line.startswith("$UGEKF,"):
        return None
    star = line.rfind("*")
    if star < 1 or star + 3 > len(line):
        return None
    body = line[1:star]
    try:
        checksum = 0
        for char in body:
            checksum ^= ord(char)
        if checksum != int(line[star + 1:star + 3], 16):
            return None
        values = body.split(",")[1:]
        if len(values) not in EKF_FIELD_COUNTS:
            return None
        row = {name: int(raw) if name in EKF_INT_FIELDS else float(raw)
               for name, raw in zip(EKF_FIELDS, values)}
        for name in EKF_GPS_FIELDS:
            if name not in row or name in ("gps_n", "gps_e"):
                continue
            limit = _GPS_COORDINATES.get(name)
            if limit is not None:
                if not -limit <= row[name] <= limit:
                    return None
            elif not 0 <= row[name] <= 0xFFFFFFFF:
                return None
        for name in EKF_BARO_FIELDS[4:]:
            if name in row and not 0 <= row[name] <= (1 if name == "imu_baro_valid" else 0xFFFFFFFF):
                return None
        for name in EKF_PRESSURE_FIELDS:
            if name not in row:
                continue
            value = row[name]
            if name in _PRESSURE_VALUE_FIELDS:
                if math.isnan(value):
                    row[name] = None
                elif not math.isfinite(value):
                    return None
            elif not 0 <= value <= _PRESSURE_INT_LIMITS.get(name, 0xFFFFFFFF):
                return None
    except (ValueError, OverflowError):
        return None
    for name in EKF_EXTENSION_FIELDS:
        row.setdefault(name, None)
    return row


def ekf_baro_invalid_fields(row, include_stale=True):
    """IMU 气压有自己的有效位与样本年龄，不用 EKF 的 fl 代替。"""
    invalid = {}
    valid = row.get("imu_baro_valid")
    age = row.get("imu_baro_age_ms")
    for name in EKF_BARO_FIELDS:
        if name in row and row[name] is None:
            invalid[name] = "imu_baro_not_reported"
    if valid is None:
        return invalid
    for name in EKF_BARO_VALUE_FIELDS:
        if name not in row:
            continue
        value = row[name]
        if valid != 1 or age is None or age == UGPS_UNKNOWN_AGE:
            invalid.setdefault(name, "imu_baro_unavailable")
        elif not isinstance(value, (int, float)) or not math.isfinite(value) or abs(value) > 1e6:
            invalid.setdefault(name, "imu_baro_invalid_value")
        elif name in ("imu_baro_pressure", "imu_baro_pressure_contrast") and value <= 0:
            invalid.setdefault(name, "imu_baro_invalid_value")
        elif include_stale and age > EKF_BARO_STALE_MS:
            invalid.setdefault(name, "imu_baro_stale")
    if age == UGPS_UNKNOWN_AGE:
        invalid["imu_baro_age_ms"] = "imu_baro_age_unknown"
    return invalid


def format_ekf_baro(row):
    """显示最新气压样本；seq 每收一帧增加，遥测不会消费 IMU updated 标志。"""
    invalid = ekf_baro_invalid_fields(row, include_stale=False)
    age = row.get("imu_baro_age_ms")
    sequence = row.get("imu_baro_seq")
    age_text = "N/A" if age is None or age == UGPS_UNKNOWN_AGE else "%dms" % age
    seq_text = "N/A" if sequence is None else str(sequence)
    if any(name in invalid or row.get(name) is None for name in EKF_BARO_VALUE_FIELDS):
        values = "N/A"
    else:
        # 本地协议未核定物理单位，保持设备原始值，不附加推测的单位或换算。
        values = "pressure=%.3f,pressure_contrast=%.3f,temperature=%.3f,height=%.3f,原始值,%s" % (
            row["imu_baro_pressure"], row["imu_baro_pressure_contrast"],
            row["imu_baro_temperature"], row["imu_baro_height"],
            "当前" if age <= EKF_BARO_STALE_MS else "历史")
    return "IMU_BARO(%s,seq=%s,age=%s)" % (values, seq_text, age_text)


def format_ekf_pressure(row):
    """显示水压深度链路和融合计数；仅旧格式不占用显示行。"""
    status = row.get("pressure_status")
    if status is None:
        return ""

    def bar_text(value):
        return f"{value:.5f}bar" if isinstance(value, (int, float)) and math.isfinite(value) else "--"

    age = row.get("pressure_sample_age_ms")
    age_known = type(age) is int and 0 <= age < UGPS_UNKNOWN_AGE
    pressure = bar_text(row.get("pressure_bar")) if row.get("pressure_valid") == 1 and age_known else "--"
    age_text = f"{age}ms" if age_known else "--"
    if pressure != "--" and age > _PRESSURE_MAX_AGE_MS:
        pressure += "(历史)"
    zero = (bar_text(row.get("pressure_zero_bar")) if row.get("pressure_zero_valid") == 1
            else f"{row.get('pressure_zero_samples', 0)}帧")
    counts = "/".join(str(row.get(name, "--")) for name in ("pressure_push_count", "accD", "rejD"))
    driver_error = row.get("pressure_driver_error")
    error_text = f" 驱动错={driver_error}" if driver_error else ""
    return (f"水压：{_PRESSURE_STATUS_NAMES.get(status, '未知')} {pressure} 零点={zero} "
            f"龄={age_text} 投/收/拒={counts}{error_text}")


def ekf_gps_invalid_fields(row, include_stale=True):
    """复用 UGPS 的有效位规则；EKF 有效不等于 GPS 有定位。"""
    mapping = {"gps_lat_e7": "lat_e7", "gps_lon_e7": "lon_e7",
               "gps_n": "meas_n_mm", "gps_e": "meas_e_mm",
               "gps_origin_id": "origin_id", "gps_origin_lat_e7": "origin_lat_e7",
               "gps_origin_lon_e7": "origin_lon_e7", "gps_rx_age_ms": "rx_age_ms",
               "gps_fuse_age_ms": "fuse_age_ms"}
    # 这里只复用有效位判断，不做 mm/m 换算；线上 gps_n/e 本身就是米。
    source = {target: row[name] for name, target in mapping.items() if name in row}
    source.update(schema=2, flags=row.get("gps_flags"))
    invalid = ugps_invalid_fields(source)
    result = {name: invalid[target] for name, target in mapping.items() if target in invalid}
    for name in EKF_GPS_FIELDS:
        if name in row and row[name] is None:
            result[name] = "gps_not_reported"
    if row.get("gps_flags") is not None:
        if not row["gps_flags"] & 2:
            for name in ("pN", "pE"):
                if name in row:
                    result[name] = "gps_not_anchored"
        age = row.get("gps_rx_age_ms")
        if include_stale and (age is None or age > EKF_GPS_STALE_MS or row.get("gps_state") in (3, 4)):
            for name in ("gps_lat_e7", "gps_lon_e7", "gps_n", "gps_e"):
                if name in row:
                    result.setdefault(name, "gps_measurement_stale")
    return result


def format_ekf_position(row):
    """显示同一快照中的天线定位与 EKF 位置；历史 GPS 不能伪装成当前定位。"""
    invalid = ekf_gps_invalid_fields(row, include_stale=False)
    flags = row.get("gps_flags") or 0
    state = row.get("gps_state")
    rx_age = row.get("gps_rx_age_ms")
    fuse_age = row.get("gps_fuse_age_ms")
    reported = row.get("gps_flags") is not None

    def age_text(value):
        return "N/A" if value is None or value == UGPS_UNKNOWN_AGE else "%dms" % value

    def pair(north, east):
        n, e = row.get(north), row.get(east)
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (n, e)):
            return "N/A"
        return "N=%.3f,E=%.3f m" % (n, e)

    gps = "N/A"
    if all(name not in invalid and row.get(name) is not None for name in ("gps_lat_e7", "gps_lon_e7")):
        current = rx_age is not None and rx_age <= EKF_GPS_STALE_MS and state not in (3, 4)
        gps = "lat=%.7f,lon=%.7f,%s" % (
            row["gps_lat_e7"] / 1e7, row["gps_lon_e7"] / 1e7, "当前" if current else "历史")
    gps_xy = pair("gps_n", "gps_e") if not any(name in invalid for name in ("gps_n", "gps_e")) else "N/A"
    origin = "N/A"
    if flags & 1 and not any(name in invalid for name in ("gps_origin_id", "gps_origin_lat_e7", "gps_origin_lon_e7")):
        origin = "%d(lat=%.7f,lon=%.7f)" % (row["gps_origin_id"], row["gps_origin_lat_e7"] / 1e7, row["gps_origin_lon_e7"] / 1e7)
    if reported and not flags & 2:
        ekf_xy = "N/A,未锚定"
    else:
        aided = flags & 4 and state in (1, 2) and fuse_age is not None and fuse_age <= 5000
        label = ("辅助" if aided else "推算") if reported else "原点状态未知"
        ekf_xy = pair("pN", "pE") + "," + label
    return "EKF_XY(%s) GPS(%s) GPS_XY(%s) origin=%s gps=%s rx=%s fuse=%s" % (
        ekf_xy, gps, gps_xy, origin, UGPS_STATE_NAMES.get(state, "N/A"),
        age_text(rx_age), age_text(fuse_age))
