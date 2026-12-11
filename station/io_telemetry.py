"""UART7 收发与 EKF 调度诊断，板端时刻和耗时单位均为毫秒。"""

import re


UGIO_FIELDS = [
    "schema", "seq", "t_ms", "rx_loops", "last_rx_task_ms",
    "max_rx_task_gap_ms", "rx_lines", "last_lf_rx_ms", "last_lf_task_ms",
    "last_lf_wait_ms", "max_lf_wait_ms", "uart_drop", "gnss_lines",
    "last_gnss_rx_ms", "last_gnss_wait_ms", "max_gnss_wait_ms",
    "tx_loops", "last_tx_task_ms", "max_tx_task_gap_ms",
    "rn_request_count", "last_rn_request_ms", "rn_reply_count",
    "last_rn_reply_ms", "tc_reply_count", "ekf_step_last_ms",
    "ekf_step_max_ms", "ekf_yield_count",
]
_FRAME_PATTERN = re.compile(r"\$(UGIO,[0-9,]+)\*([0-9a-fA-F]{2})(?:\r?\n)?")
_INTEGER_PATTERN = re.compile(r"[0-9]{1,10}")


def ugio_parse(line):
    """校验完整原始行，保留计数及回绕前后的原始 uint32 数值。"""
    if not isinstance(line, str) or len(line) > 384:
        return None
    match = _FRAME_PATTERN.fullmatch(line)
    if match is None:
        return None
    body, checksum_text = match.groups()
    checksum = 0
    for character in body:
        checksum ^= ord(character)
    if checksum != int(checksum_text, 16):
        return None
    values = body.split(",")[1:]
    if len(values) != len(UGIO_FIELDS) or any(
            _INTEGER_PATTERN.fullmatch(value) is None for value in values):
        return None
    row = dict(zip(UGIO_FIELDS, map(int, values)))
    if row["schema"] != 1 or any(value > 0xFFFFFFFF for value in row.values()):
        return None
    return row
