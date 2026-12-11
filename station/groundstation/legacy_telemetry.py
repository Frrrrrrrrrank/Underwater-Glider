"""把现有 contcp_t 遥测解析器接入 URGC 状态模型。

这是迁移期适配层：解析规则仍只有 contcp_t.py 一份，先保证线上字节兼容；
后续再把这些纯解析函数整体搬入 protocol 包，并让旧 CLI 反向复用。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, Optional

try:
    from ..gps_telemetry import UGPS_CSV_HEADER, UGPS_STALE_MS, ugps_csv_row, ugps_parse
except ImportError:
    from gps_telemetry import UGPS_CSV_HEADER, UGPS_STALE_MS, ugps_csv_row, ugps_parse

try:
    from ..raw_telemetry import UGRAW_CSV_HEADER, ugraw_csv_row, ugraw_parse
    from ..battery_telemetry import UGBAT_FIELDS, BATTERY_TELEMETRY_TIMEOUT_S, ugbat_parse
    from ..io_telemetry import UGIO_FIELDS, ugio_parse
except ImportError:
    from raw_telemetry import UGRAW_CSV_HEADER, ugraw_csv_row, ugraw_parse
    from battery_telemetry import UGBAT_FIELDS, BATTERY_TELEMETRY_TIMEOUT_S, ugbat_parse
    from io_telemetry import UGIO_FIELDS, ugio_parse

try:
    from ..contcp_t import (
        EKF_CSV_HEADER,
        EKF_FIELDS,
        EKF_INT_FIELDS,
        UGCTL_CSV_HEADER,
        UGCTL_FIELDS,
        UGCTL_INT_FIELDS,
        UGWRM_CSV_HEADER,
        UGWRM_FIELDS,
        UGWRM_FIELDS_V2,
        UGWRM_FIELDS_V3,
        UGWRM_INT_FIELDS,
        UGRDS_CSV_HEADER,
        UGRDS_FIELDS,
        UGRDS_INT_FIELDS,
        ekf_checksum_ok,
        ekf_csv_row,
        ekf_parse,
        ugctl_csv_row,
        ugctl_parse,
        ugwrm_csv_row,
        ugwrm_parse,
        ugrds_csv_row,
        ugrds_parse,
    )
except ImportError:
    from contcp_t import (
        EKF_CSV_HEADER,
        EKF_FIELDS,
        EKF_INT_FIELDS,
        UGCTL_CSV_HEADER,
        UGCTL_FIELDS,
        UGCTL_INT_FIELDS,
        UGWRM_CSV_HEADER,
        UGWRM_FIELDS,
        UGWRM_FIELDS_V2,
        UGWRM_FIELDS_V3,
        UGWRM_INT_FIELDS,
        UGRDS_CSV_HEADER,
        UGRDS_FIELDS,
        UGRDS_INT_FIELDS,
        ekf_checksum_ok,
        ekf_csv_row,
        ekf_parse,
        ugctl_csv_row,
        ugctl_parse,
        ugwrm_csv_row,
        ugwrm_parse,
        ugrds_csv_row,
        ugrds_parse,
    )


@dataclass(frozen=True)
class DecodedTelemetry:
    """一行板端文本解析后的主题与新鲜度约束。"""

    topic: str
    data: Dict[str, Any]
    device_tick_ms: Optional[int]
    stale_after_ms: int


# 新Web主题使用同一收包ISO时间列；板端字段及单位与共享解析器保持一致。
UGBAT_CSV_HEADER = ("host_iso",) + tuple(UGBAT_FIELDS)
UGIO_CSV_HEADER = ("host_iso",) + tuple(UGIO_FIELDS)


def ugbat_csv_row(row: Dict[str, Any]) -> list:
    return [None] + [row[name] for name in UGBAT_FIELDS]


def ugio_csv_row(row: Dict[str, Any]) -> list:
    return [None] + [row[name] for name in UGIO_FIELDS]


def decode_telemetry_line(line: str) -> Optional[DecodedTelemetry]:
    """复用站端解析器，坏帧和其他文本返回 None，不刷新任何主题。"""

    raw_line = line
    line = line.strip()
    if not line or not ekf_checksum_ok(line):
        return None

    if line.startswith("$UGRAW"):
        row = ugraw_parse(raw_line)
        topic = "ugraw"
    elif line.startswith("$UGEKF"):
        row = ekf_parse(line)
        topic = "ugekf"
    elif line.startswith("$UGCTL"):
        row = ugctl_parse(line)
        topic = "ugctl"
    elif line.startswith("$UGWRM"):
        row = ugwrm_parse(line)
        topic = "ugwrm"
    elif line.startswith("$UGPS"):
        # 原文交给严格解析器，拒绝被 strip 掩盖的损坏字符。
        row = ugps_parse(raw_line)
        topic = "ugps"
    elif line.startswith("$UGRDS"):
        # 北斗使用共享严格解析器，不将空格或损坏行尾修补成有效帧。
        row = ugrds_parse(raw_line)
        topic = "ugrds"
    elif line.startswith("$UGBAT"):
        # 共享电池解析器兼容CR/LF；接入层只允许一个正常行结束，额外CR判坏。
        complete_line = raw_line[:-2] if raw_line.endswith("\r\n") else (
            raw_line[:-1] if raw_line.endswith("\n") else raw_line)
        if "\r" in complete_line or "\n" in complete_line:
            return None
        row = ugbat_parse(complete_line)
        topic = "ugbat"
    elif line.startswith("$UGIO"):
        row = ugio_parse(raw_line)
        topic = "ugio"
    else:
        return None

    if row is None:
        return None
    return DecodedTelemetry(
        topic=topic,
        data=dict(row),
        device_tick_ms=row.get("t_ms"),
        stale_after_ms=(UGPS_STALE_MS if topic == "ugps" else
                        int(BATTERY_TELEMETRY_TIMEOUT_S * 1000) if topic == "ugbat" else
                        2000 if topic in ("ugrds", "ugio") else 500),
    )
