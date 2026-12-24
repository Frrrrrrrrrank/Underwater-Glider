"""共享遥测字段质量规则：数值可用性与接收新鲜度分别表达。"""

from __future__ import annotations

from copy import deepcopy
from math import isfinite
from typing import Any, Dict, Mapping, Tuple

try:
    from ..gps_telemetry import ugps_invalid_fields
    from ..ekf_telemetry import ekf_gps_invalid_fields, ekf_baro_invalid_fields
    from ..battery_telemetry import BATTERY_SAMPLE_MAX_AGE_MS
except ImportError:
    from gps_telemetry import ugps_invalid_fields
    from ekf_telemetry import ekf_gps_invalid_fields, ekf_baro_invalid_fields
    from battery_telemetry import BATTERY_SAMPLE_MAX_AGE_MS


# 这些字段是 EKF 估计输出；计数器、状态位、原始深度和协方差诊断仍可单独查看。
EKF_ESTIMATE_FIELDS = (
    "roll_deg", "pitch_deg", "yaw_deg", "pN", "pE", "depth",
    "vN", "vE", "vD", "bgx", "bgy", "bgz", "bax", "bay", "baz",
)
WORM_TRAVEL_FIELDS = ("stroke_percent", "mm_from_front")
WORM_FEEDBACK_FIELDS = ("pulse", "fb_rpm") + WORM_TRAVEL_FIELDS
PID_COMPUTED_FIELDS = (
    "depth", "pitch_deg", "displacement_mm", "depth_error", "pitch_error_deg",
    "displacement_error_mm", "pitch_sp_deg", "target_displacement_mm",
)
BATTERY_MEASUREMENT_FIELDS = ("adc_raw", "battery_mv", "filtered_mv")
UNKNOWN_REASONS = frozenset((
    "ekf_validity_not_reported", "worm_feedback_validity_not_reported",
    "worm_span_validity_not_reported", "roll_validity_not_reported", "pid_mode_unknown",
    "battery_initializing", "battery_validity_not_reported",
))


def _number_equals(value: Any, expected: int) -> bool:
    """与网页严格数值比较一致，不将 bool 当作板端枚举值。"""
    return type(value) in (int, float) and value == expected


def _is_uint32(value: Any) -> bool:
    """JSON 数值可带 .0；拒绝布尔、非整数、负数及超范围标志。"""
    return (type(value) in (int, float) and 0 <= value <= 0xFFFFFFFF
            and int(value) == value)


def evaluate_telemetry_quality(
    topic: str, data: Mapping[str, Any]
) -> Tuple[Dict[str, Any], Dict[str, str], Dict[str, Any]]:
    """返回独立的 JSON 数据、无效字段原因和质量摘要。

    非有限浮点数必须转为 null，否则 REST 序列化或浏览器 JSON.parse 会失败。
    板端有效位不抹去有限的原始数值，便于诊断；界面必须同时读取 invalid_fields。
    valid 仅表示通过本模块已实现的字段检查，不代表设备健康或具备控制权限。
    """

    invalid_fields: Dict[str, str] = {}

    def clean(value: Any, path: str) -> Any:
        if isinstance(value, float) and not isfinite(value):
            invalid_fields[path] = "non_finite"
            return None
        if isinstance(value, Mapping):
            return {
                key: clean(item, "{}.{}".format(path, key) if path else str(key))
                for key, item in value.items()
            }
        if isinstance(value, (list, tuple)):
            return [clean(item, "{}[{}]".format(path, index)) for index, item in enumerate(value)]
        return deepcopy(value)

    cleaned = clean(dict(data), "")
    unknown_reasons = []

    def mark(fields: Tuple[str, ...], reason: str) -> None:
        for name in fields:
            if name in cleaned:
                # 非有限数优先保留直接原因；同字段有多个有效位时保留首个失败原因。
                invalid_fields.setdefault(name, reason)

    if topic.startswith("auv_"):
        # 水平位置、绝对航向无效不影响独立的横滚和俯仰。yaw_deg 可为 null。
        fields = {"auv_attitude": ("roll_deg", "pitch_deg"), "auv_depth": ("depth_m",),
                  "auv_pressure": ("pressure_pa",), "auv_estimator": ("reset_count",)}
        if cleaned.get("valid") is not True:
            invalid_fields["valid"] = str(cleaned.get("reason") or "auv_invalid")
            mark(fields.get(topic, ()), invalid_fields["valid"])
        for key in fields.get(topic, ()):
            if type(cleaned.get(key)) not in (int, float):
                invalid_fields.setdefault(key, "missing_measurement")
    elif topic == "ugekf":
        flags = cleaned.get("fl")
        if _is_uint32(flags):
            if not int(flags) & (1 << 1):
                mark(EKF_ESTIMATE_FIELDS, "ekf_not_valid")
        else:
            mark(EKF_ESTIMATE_FIELDS + ("fl",), "ekf_validity_not_reported")
            unknown_reasons.append("ekf_validity_not_reported")
        for field, reason in ekf_gps_invalid_fields(cleaned).items():
            invalid_fields.setdefault(field, reason)
        for field, reason in ekf_baro_invalid_fields(cleaned).items():
            invalid_fields.setdefault(field, reason)
    elif topic == "ugps":
        for field, reason in ugps_invalid_fields(cleaned).items():
            invalid_fields.setdefault(field, reason)
    elif topic == "ugbat":
        # ADC样本年龄由板端报告；1Hz遥测停流另由3000ms主题时效判断。
        # 不叠加PC接收年龄，否则正常1Hz报文会每秒闪过一次无效状态。
        state = cleaned.get("state")
        valid = cleaned.get("valid")
        sample_age_ms = cleaned.get("sample_age_ms")
        if _number_equals(state, 0):
            mark(BATTERY_MEASUREMENT_FIELDS, "battery_initializing")
        elif _number_equals(valid, 0) or _number_equals(state, 4):
            mark(BATTERY_MEASUREMENT_FIELDS, "battery_invalid")
        elif (not _number_equals(valid, 1)
              or not any(_number_equals(state, expected) for expected in (1, 2, 3))
              or not _is_uint32(sample_age_ms)):
            mark(BATTERY_MEASUREMENT_FIELDS, "battery_validity_not_reported")
        elif sample_age_ms > BATTERY_SAMPLE_MAX_AGE_MS:
            mark(BATTERY_MEASUREMENT_FIELDS, "battery_sample_stale")
    elif topic == "ugrds":
        # 本机缓存定位和收到的目标是两个独立对象，不用无效标志下的旧坐标填0。
        if not _number_equals(cleaned.get("has_cached_fix"), 1):
            mark(("local_latitude_deg_e7", "local_longitude_deg_e7"), "rdss_no_cached_fix")
        if not _number_equals(cleaned.get("target_valid"), 1):
            mark(("target_latitude_deg_e7", "target_longitude_deg_e7"), "rdss_no_target")
    elif topic == "ugctl":
        # 模式/请求目标仍可诊断；只有板端停算后清零的八个计算字段受门控。
        mode = cleaned.get("mode")
        if _number_equals(mode, 0):
            mark(PID_COMPUTED_FIELDS, "pid_off")
        elif not (_number_equals(mode, 1) or _number_equals(mode, 2)):
            mark(PID_COMPUTED_FIELDS, "pid_mode_unknown")
        elif not (_number_equals(cleaned.get("armed"), 1)
                  and _number_equals(cleaned.get("output_valid"), 1)
                  and _number_equals(cleaned.get("fault"), 0)):
            mark(PID_COMPUTED_FIELDS, "pid_feedback_inactive")
    elif topic == "ugwrm":
        # 与网页顺序一致：先校准参考，再跨度有效性，最后驱动反馈时效。
        if not _number_equals(cleaned.get("ref_kind"), 2):
            mark(WORM_TRAVEL_FIELDS, "worm_not_calibrated" if
                 _number_equals(cleaned.get("ref_kind"), 1) else "worm_reference_invalid")
        if _number_equals(cleaned.get("span_valid"), 0):
            mark(WORM_TRAVEL_FIELDS, "worm_span_invalid")
        elif not _number_equals(cleaned.get("span_valid"), 1):
            mark(WORM_TRAVEL_FIELDS, "worm_span_validity_not_reported")
            unknown_reasons.append("worm_span_validity_not_reported")
        # data_fresh 判的是板端驱动器反馈，不等于主机刚收到这条遥测。
        if _number_equals(cleaned.get("data_fresh"), 0):
            mark(WORM_FEEDBACK_FIELDS, "worm_feedback_stale")
        elif not _number_equals(cleaned.get("data_fresh"), 1):
            mark(WORM_FEEDBACK_FIELDS, "worm_feedback_validity_not_reported")
            unknown_reasons.append("worm_feedback_validity_not_reported")
        # roll 为软件脉冲估算，参考有效性独立于 pitch 的驱动反馈新鲜度。
        if _number_equals(cleaned.get("roll_valid"), 0):
            mark(("roll_percent",), "roll_reference_invalid")
        elif not _number_equals(cleaned.get("roll_valid"), 1):
            mark(("roll_percent",), "roll_validity_not_reported")
            unknown_reasons.append("roll_validity_not_reported")

    # 未上报与明确失效分别表达；两者的相关数值均不可作为有效反馈显示。
    reasons = list(dict.fromkeys(list(invalid_fields.values()) + unknown_reasons))
    invalid = any(reason not in UNKNOWN_REASONS for reason in invalid_fields.values())
    status = "invalid" if invalid else ("unknown" if reasons else "valid")
    return cleaned, invalid_fields, {"status": status, "reasons": reasons}
