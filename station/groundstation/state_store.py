"""线程安全的 URGC 最新状态仓库。"""

from __future__ import annotations

from copy import deepcopy
from dataclasses import replace
from threading import Condition, RLock
from time import monotonic
from typing import Any, Callable, Dict, Iterable, Mapping, Optional, Tuple

from .models import (
    BackendInfo,
    DEFAULT_REQUIRED_TOPICS,
    DeviceLinkState,
    GroundStationSnapshot,
    LinkStatus,
    TelemetrySample,
    utc_now_iso,
)


SnapshotResult = Tuple[int, Dict[str, Any]]
WaitResult = Tuple[int, Dict[str, Any], bool]
TelemetryIdentity = Tuple[str, Optional[int], int, int]


def telemetry_identity(topic: str, data: Mapping[str, Any]) -> Optional[TelemetryIdentity]:
    """给状态与记录共用的帧身份；缺少合法序号/板时的旧数据不去重。

    协议解析后的这三个字段为整数，bool 不能冒充 0/1。身份不比较大小，
    因而板端重启、计数回绕或不同 schema 的首帧仍可正常接收。
    会话和来源由调用方隔离，避免跨连接把同号新帧当作重传。
    """

    sequence, tick_ms = data.get("seq"), data.get("t_ms")
    schema = data.get("schema")
    if any(type(value) is not int or not 0 <= value <= 0xFFFFFFFF
           for value in (sequence, tick_ms)):
        return None
    if "schema" in data and (type(schema) is not int or not 0 <= schema <= 0xFFFFFFFF):
        return None
    return topic, schema, sequence, tick_ms


class StateStore:
    """保存最新状态，并为多个只读前端提供一致快照。

    Condition 同时承担互斥锁和变更通知：未来唯一 TCP 接收线程写入状态时，
    REST/WS 读取者不会看到“字段只更新了一半”的撕裂快照。
    """

    def __init__(
        self,
        clock: Callable[[], float] = monotonic,
        *,
        required_topics: Iterable[str] = DEFAULT_REQUIRED_TOPICS,
    ) -> None:
        # 订阅要求是会话配置；不能只凭先到的一条主题就宣称所有遥测齐全。
        if isinstance(required_topics, str):
            raise ValueError("required_topics 必须是主题名称集合")
        topics = tuple(required_topics)
        if any(not isinstance(topic, str) or not topic.strip() for topic in topics):
            raise ValueError("required_topics 不得含空主题或非字符串")
        self._required_topics = tuple(dict.fromkeys(topic.strip() for topic in topics))
        self._clock = clock
        self._condition = Condition(RLock())
        self._generation = 0
        self._backend = BackendInfo()
        self._device_link = DeviceLinkState()
        self._telemetry: Dict[str, TelemetrySample] = {}
        self._topic_generations: Dict[str, int] = {}
        self._external = None

    def replace_external(self, vehicle, link, samples, required):
        """在同一次发布中替换上游给出的整帧，保留上游质量和采样年龄。

        样本的 age_ms 是上游给出的年龄；读取时再加上本机单调时钟自接收起的经过时间。
        """
        with self._condition:
            self._external = [deepcopy(vehicle), deepcopy(link), deepcopy(samples),
                              list(required), self._clock()]
            self._publish_locked()

    def update_external_link(self, link):
        """只合并链路字段；样本、清单及其接收时刻不变，旧值年龄继续增长。

        上游断开时使用：页面仍能看到最后的值和 last_rx_at，但 status 非 connected
        会把全部样本判为不新鲜，且之后不会因为这次调用被“续命”。
        """
        with self._condition:
            if self._external is None:
                self._external = [{}, {}, {}, [], self._clock()]
            merged = dict(self._external[1])
            merged.update(deepcopy(link))
            self._external[1] = merged
            self._publish_locked()

    def _snapshot_locked(self) -> GroundStationSnapshot:
        return GroundStationSnapshot(
            backend=self._backend,
            device_link=self._device_link,
            telemetry=dict(self._telemetry),
            required_topics=self._required_topics,
        )

    def _public_snapshot_locked(self) -> Dict[str, Any]:
        now = self._clock()
        result = self._snapshot_locked().to_public_dict(self._generation, now)
        if self._external is None:
            return result
        vehicle, link, samples, required, received = self._external
        result["vehicle"] = dict(vehicle)
        result["device_link"].update(link)
        telemetry = deepcopy(samples)
        result["telemetry"] = telemetry
        status = result["device_link"].get("status")
        connected = status == "connected"
        for item in telemetry.values():
            item["age_ms"] += max(0, int((now - received) * 1000))
            item["fresh"] = connected and item["fresh"] and item["age_ms"] <= item["stale_after_ms"]
        missing = [name for name in required if name not in telemetry]
        stale = [name for name, item in telemetry.items() if not item["fresh"]]
        # 与 GroundStationSnapshot 的判定顺序和原因保持一致；无清单时全部样本参与判定。
        freshness = required or list(telemetry)
        reason = None
        if not connected:
            reason = "device_link_{}".format(status)
        elif not telemetry:
            reason = "no_telemetry"
        elif missing:
            reason = "missing_telemetry"
        elif any(name in stale for name in freshness):
            reason = "stale_telemetry"
        result["state"].update(required_topics=list(required), missing_topics=missing,
                               stale_topics=stale, stale_reason=reason, overall_fresh=reason is None)
        return result

    def _publish_locked(self) -> None:
        self._generation += 1
        self._condition.notify_all()

    def read(self) -> SnapshotResult:
        """原子读取当前 generation 与完整公开快照。"""

        with self._condition:
            return self._generation, self._public_snapshot_locked()

    def control_observation(self) -> tuple:
        """控制服务一次读取连接身份和两类反馈，保留原接收时刻及各主题代数。"""
        with self._condition:
            states = []
            for topic in ("ugctl", "ugwrm"):
                sample = self._telemetry.get(topic)
                states.append((self._topic_generations.get(topic, 0),
                               deepcopy(dict(sample.data)) if sample else None,
                               sample.received_monotonic_s if sample else None))
            return self._device_link.to_public_dict(), states[0], states[1]

    def wait_for_change(self, after_generation: int, timeout_s: float) -> WaitResult:
        """等待 generation 前进；超时用于让 WebSocket 发送心跳。"""

        if timeout_s < 0.0:
            raise ValueError("timeout_s 不得为负数")
        with self._condition:
            changed = self._condition.wait_for(
                lambda: self._generation > after_generation,
                timeout=timeout_s,
            )
            return self._generation, self._public_snapshot_locked(), bool(changed)

    def set_link(
        self,
        status: LinkStatus,
        *,
        peer: Optional[str] = None,
        session_id: Optional[str] = None,
        last_error: Optional[str] = None,
    ) -> int:
        """发布设备链路状态；真正的 ConnectionManager 后续只调用此接口。"""

        if not isinstance(status, LinkStatus):
            status = LinkStatus(status)

        now = utc_now_iso()
        with self._condition:
            connected_at = self._device_link.connected_at
            if status is LinkStatus.CONNECTED and self._device_link.status is not LinkStatus.CONNECTED:
                connected_at = now
            elif status is LinkStatus.STOPPED:
                connected_at = None

            self._device_link = replace(
                self._device_link,
                status=status,
                peer=peer,
                session_id=session_id,
                connected_at=connected_at,
                last_error=last_error,
            )
            self._publish_locked()
            return self._generation

    def publish_telemetry(
        self,
        topic: str,
        data: Mapping[str, Any],
        *,
        source: str = "ethernet_tcp",
        sampled_at: Optional[str] = None,
        device_tick_ms: Optional[int] = None,
        session_id: Optional[str] = None,
        stale_after_ms: int = 500,
    ) -> int:
        """原子替换某一主题的最新遥测，并记录主机接收时刻。"""

        topic = topic.strip()
        if not topic:
            raise ValueError("topic 不得为空")
        if stale_after_ms <= 0:
            raise ValueError("stale_after_ms 必须大于 0")

        received_at = utc_now_iso()
        with self._condition:
            previous = self._telemetry.get(topic)
            identity = telemetry_identity(topic, data)
            if (identity is not None and previous is not None and
                    previous.session_id == session_id and
                    previous.source == source and
                    telemetry_identity(topic, previous.data) == identity):
                # 同一主题连续重传旧帧，不刷新值、接收年龄或变更序号。
                return self._generation
            self._telemetry[topic] = TelemetrySample(
                topic=topic,
                source=source,
                sampled_at=sampled_at,
                received_at=received_at,
                received_monotonic_s=self._clock(),
                stale_after_ms=stale_after_ms,
                device_tick_ms=device_tick_ms,
                session_id=session_id,
                data=deepcopy(dict(data)),
            )
            self._device_link = replace(self._device_link, last_rx_at=received_at)
            self._publish_locked()
            self._topic_generations[topic] = self._generation
            return self._generation

    def publish_and_snapshot(
        self, topic: str, data: Mapping[str, Any], **kwargs: Any,
    ) -> Tuple[int, Dict[str, Any], bool]:
        """原子发布并取得本次公开样本，供记录和 API 使用相同质量结论。

        第三项表示连续重传被忽略；此时返回仍在老化的上一份样本。
        嵌套调用使用同一 RLock，不让其它写入夹在发布与读回之间。
        """

        with self._condition:
            previous_generation = self._generation
            generation = self.publish_telemetry(topic, data, **kwargs)
            sample = self._telemetry[topic.strip()].to_public_dict(self._clock())
            return generation, sample, generation == previous_generation

    def mark_tx(self) -> int:
        """记录最近一次 socket 写入时刻；它不等同于板端 ACK。"""

        with self._condition:
            self._device_link = replace(self._device_link, last_tx_at=utc_now_iso())
            self._publish_locked()
            return self._generation

    def clear_session_telemetry(self) -> int:
        """新连接会话开始前清空旧遥测，防止把上一会话误判为在线数据。"""

        with self._condition:
            self._telemetry.clear()
            self._topic_generations.clear()
            self._publish_locked()
            return self._generation
