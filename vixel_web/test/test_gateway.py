import io
import threading
from http.server import ThreadingHTTPServer
from types import SimpleNamespace

import pytest
from vixel_interfaces.msg import Sensor

from vixel_web.gateway import (
    camera_feature_to_dict,
    capture_operation_to_dict,
    capture_record_to_dict,
    capture_session_to_dict,
    GatewayNode,
    group_to_dict,
    Handler,
    VixelHTTPServer,
    allowed_gateway_hosts,
    health_response,
    is_routine_snapshot_request,
    known_sensor_to_dict,
    recording_runtime_settings,
    request_guard_error,
    sensor_to_dict,
)


def test_camera_feature_metadata_is_exposed_as_typed_json():
    feature = SimpleNamespace(
        name="ExposureTime", display_name="Exposure time", category="Acquisition",
        value_type="float", readable=True, writable=True, available=True,
        editable=True, current_value_json="1500.5", minimum_value_json="10.0",
        maximum_value_json="200000.0", increment_value_json="1.0",
        enum_values=[], unit="us", description="Exposure duration",
        visibility="beginner", representation="linear",
        selector_context_json='{"ExposureMode":"Timed"}', lock_reason="",
    )

    value = camera_feature_to_dict(feature)

    assert value["current_value"] == 1500.5
    assert value["minimum"] == 10.0
    assert value["selector_context"] == {"ExposureMode": "Timed"}
    assert value["editable"] is True


def test_camera_profile_import_parses_yaml_and_does_not_overwrite_by_default():
    node = GatewayNode.__new__(GatewayNode)
    received = {}
    node.upsert_camera_profile = (
        lambda name, profile: received.update(name=name, profile=profile)
        or {"success": True, "message": "saved"}
    )

    result = node.import_camera_profile({
        "profile_yaml": """schema_version: 2
name: indoor_auto
scope: portable
settings:
  exposure_auto: Continuous
"""
    })

    assert result["success"] is True
    assert received["name"] == "indoor_auto"
    assert received["profile"]["overwrite"] is False


def test_camera_profile_import_rejects_non_mapping_yaml():
    node = GatewayNode.__new__(GatewayNode)

    with pytest.raises(ValueError, match="must contain a mapping"):
        node.import_camera_profile({"profile_yaml": "- invalid\n- profile\n"})


def test_unavailable_ros_service_error_names_the_service():
    node = GatewayNode.__new__(GatewayNode)
    client = SimpleNamespace(
        srv_name="/vixel/start_capture_sequence",
        wait_for_service=lambda timeout_sec: False,
    )

    with pytest.raises(RuntimeError, match="/vixel/start_capture_sequence"):
        node.call_service(client, object())


def test_multi_group_capture_defaults_to_staggered_actions():
    groups, _request_id, synchronize, _metadata = GatewayNode._capture_operation_request({
        "group_ids": ["front", "back"],
    })

    assert groups == ["front", "back"]
    assert synchronize is False


def test_cross_group_synchronization_remains_explicitly_available():
    _groups, _request_id, synchronize, _metadata = GatewayNode._capture_operation_request({
        "group_ids": ["front", "back"], "synchronize_groups": True,
    })

    assert synchronize is True


def test_group_ptp_locking_members_are_exposed_as_json():
    group = SimpleNamespace(
        group_id="front",
        provider="genicam",
        member_ids=["camera_a", "camera_b"],
        missing_policy="strict",
        trigger_source="Action0",
        operating_mode="capture",
        preview_rate_hz=2.0,
        preferred_master_id="",
        synchronization_method="ptp_relocking",
        ptp_ready=False,
        synchronized_member_ids=["camera_a"],
        locking_member_ids=["camera_b"],
        unsynchronized_member_ids=[],
        max_ptp_offset_ns=1200,
        requested_capture_interval_ms=200,
        cadence_configured=True,
        cadence_ready=True,
        minimum_capture_interval_ms=192,
        maximum_capture_rate_hz=5.208333,
        action_queue_size=4,
        cadence_limit_reason="camera_b: frame period requires 182 ms plus 10 ms margin",
        ready=False,
        online_member_ids=["camera_a", "camera_b"],
        missing_member_ids=[],
        last_error="PTP lock not ready for: camera_b",
    )

    value = group_to_dict(group)

    assert value["locking_member_ids"] == ["camera_b"]
    assert value["ready"] is False
    assert value["synchronization_method"] == "ptp_relocking"
    assert value["requested_capture_interval_ms"] == 200
    assert value["cadence_configured"] is True
    assert value["cadence_ready"] is True
    assert value["minimum_capture_interval_ms"] == 192
    assert value["action_queue_size"] == 4


def test_sensor_capture_readiness_is_exposed_as_json():
    sensor = Sensor()
    sensor.sensor_id = "camera_a"
    sensor.operating_mode = "capture"
    sensor.capture_ready = True

    value = sensor_to_dict(sensor)

    assert value["capture_ready"] is True


def test_sensor_stream_health_is_exposed_as_json():
    sensor = Sensor()
    sensor.sensor_id = "camera_a"
    sensor.stream_health_state = "degraded"
    sensor.stream_completed_buffers = 100
    sensor.stream_failed_buffers = 3
    sensor.stream_underruns = 2
    sensor.stream_resent_packets = 45
    sensor.stream_missing_packets = 6
    sensor.stream_restart_count = 1

    value = sensor_to_dict(sensor)

    assert value["stream_health_state"] == "degraded"
    assert value["stream_completed_buffers"] == 100
    assert value["stream_failed_buffers"] == 3
    assert value["stream_underruns"] == 2
    assert value["stream_resent_packets"] == 45
    assert value["stream_missing_packets"] == 6
    assert value["stream_restart_count"] == 1


def test_preview_subscription_is_created_once_and_refreshed_until_lease_expires():
    node = GatewayNode.__new__(GatewayNode)
    node.lock = threading.RLock()
    node.changed = threading.Condition(node.lock)
    node.callback_group = object()
    node.preview_topics = {"camera_a": "/camera_a/compressed"}
    node.preview_demand = {}
    node.preview_demand_timeout_sec = 5.0
    node.image_subscriptions = {}
    created = []
    destroyed = []
    node.create_subscription = lambda *args, **kwargs: created.append((args, kwargs)) or object()
    node.destroy_subscription = destroyed.append

    assert node.request_preview("camera_a") is True
    first_requested_at = node.preview_demand["camera_a"]
    assert node.request_preview("camera_a") is True
    assert len(created) == 1
    assert node.preview_demand["camera_a"] >= first_requested_at

    node._expire_preview_demand(node.preview_demand["camera_a"] + 4.9)
    assert "camera_a" in node.image_subscriptions
    node._expire_preview_demand(node.preview_demand["camera_a"] + 5.0)
    assert "camera_a" not in node.image_subscriptions
    assert len(destroyed) == 1


def test_preview_request_rejects_unknown_or_ineligible_camera():
    node = GatewayNode.__new__(GatewayNode)
    node.lock = threading.RLock()
    node.changed = threading.Condition(node.lock)
    node.preview_topics = {}
    node.preview_demand = {}
    node.image_subscriptions = {}

    assert node.request_preview("camera_missing") is False


def test_capture_record_is_exposed_as_json():
    class Stamp:
        sec = 12
        nanosec = 34

    class Record:
        capture_id = "capture_test"
        group_id = "pair"
        status = "complete"
        directory = "/tmp/capture_test"
        message = "saved"
        started_at = "2026-07-28T10:00:00.000Z"
        completed_at = "2026-07-28T10:00:01.000Z"
        scheduled_time = Stamp()
        trigger_span_ns = 1200
        requested_sensor_ids = ["a", "b"]
        participating_sensor_ids = ["a", "b"]
        saved_sensor_ids = ["a", "b"]
        missing_sensor_ids = []

    value = capture_record_to_dict(Record())
    assert value["capture_id"] == "capture_test"
    assert value["scheduled_time"] == {"sec": 12, "nanosec": 34}
    assert value["saved_sensor_ids"] == ["a", "b"]
    assert value["trigger_span_ns"] == 1200


def test_capture_operation_is_exposed_as_json():
    stamp = SimpleNamespace(sec=12, nanosec=34)
    operation = SimpleNamespace(
        operation_id="operation_1", kind="sequence", status="running",
        message="capturing", group_ids=["front", "back"], requested_cycles=10,
        scheduled_cycles=4, completed_cycles=2, failed_cycles=0, pending_saves=4,
        capture_ids=["run_1_front"], capture_id_count=8,
        capture_ids_truncated=True, first_scheduled_time=stamp,
        last_scheduled_time=stamp, interval_ms=500, synchronize_groups=True,
        metadata_json='{"job":"test"}',
    )

    value = capture_operation_to_dict(operation)

    assert value["interval_ms"] == 500
    assert value["group_ids"] == ["front", "back"]
    assert value["capture_id_count"] == 8
    assert value["capture_ids_truncated"] is True
    assert value["metadata"] == {"job": "test"}


def test_capture_session_is_exposed_as_json():
    session = SimpleNamespace(
        session_id="session_1", owner_id="machine-controller",
        target_kind="group", target_ids=["front"], group_ids=["front"],
        sensor_ids=["left", "right"], requested_interval_ms=250,
        exclusive=False, status="active", message="capture session active",
        expires_at=SimpleNamespace(sec=12, nanosec=34),
    )

    value = capture_session_to_dict(session)

    assert value["session_id"] == "session_1"
    assert value["sensor_ids"] == ["left", "right"]
    assert value["requested_interval_ms"] == 250
    assert value["expires_at"] == {"sec": 12, "nanosec": 34}


def test_gateway_keeps_only_recent_terminal_operations():
    node = GatewayNode.__new__(GatewayNode)
    node.lock = threading.RLock()
    node.changed = threading.Condition(node.lock)
    node.generation = 0
    node.operation_history_limit = 2
    node.operations = {
        "old": {"state": "succeeded"},
        "middle": {"state": "failed"},
        "new": {"state": "running"},
    }

    node._update_operation("new", state="succeeded")

    assert list(node.operations) == ["middle", "new"]


def test_gateway_rejects_work_above_the_active_operation_limit():
    node = GatewayNode.__new__(GatewayNode)
    node.lock = threading.RLock()
    node.changed = threading.Condition(node.lock)
    node.generation = 0
    node.max_active_operations = 64
    node.operations = {
        f"operation_{index}": {"state": "running"} for index in range(64)
    }

    with pytest.raises(RuntimeError, match="active operation limit"):
        node.start_operation("enroll", "camera", lambda _: {"success": True})


def test_capture_deadline_tracks_supported_recorder_timeout():
    assert recording_runtime_settings({})["capture_result_timeout_sec"] == 40.0
    assert recording_runtime_settings({
        "recording": {"capture_timeout_ms": 60000}
    })["capture_result_timeout_sec"] == 140.0


def test_capture_result_timeout_requests_goal_cancellation():
    class PendingResult:
        def done(self):
            return False

    result_future = PendingResult()
    cancel_future = object()
    handle = SimpleNamespace(
        get_result_async=lambda: result_future,
        cancel_goal_async=lambda: cancel_future,
    )
    calls = []
    node = GatewayNode.__new__(GatewayNode)
    node.capture_result_timeout_sec = 40.0

    def wait_future(future, timeout):
        calls.append((future, timeout))
        if future is result_future:
            raise TimeoutError("deadline")
        return SimpleNamespace(goals_canceling=[object()])

    node.wait_future = wait_future

    with pytest.raises(TimeoutError, match="cancellation requested"):
        node._wait_for_capture_result(handle)
    assert calls == [(result_future, 40.0), (cancel_future, 5.0)]


def test_health_response_tracks_manager_age_and_counts():
    snapshot = {
        "sensors": [
            {"sensor_id": "camera_a", "enrolled": True, "online": True},
            {"sensor_id": "camera_b", "enrolled": True, "online": False},
            {"sensor_id": "candidate", "enrolled": False, "online": True},
        ]
    }
    frames = {"camera_a": (b"jpeg", 99.0, 1)}

    status, value = health_response(snapshot, 98.0, frames, now=100.0)
    assert status == 200
    assert value == {
        "status": "ok",
        "manager_state_age_ms": 2000,
        "sensor_count": 2,
        "online_sensor_count": 1,
        "preview_sensor_count": 1,
    }

    status, value = health_response(snapshot, 90.0, frames, now=100.0)
    assert status == 503
    assert value["status"] == "degraded"

    status, value = health_response(snapshot, 0.0, frames, now=100.0)
    assert status == 503
    assert value["status"] == "starting"
    assert value["manager_state_age_ms"] is None


class _FakeRequest:
    def __init__(self):
        self.response = b""

    def sendall(self, value):
        self.response += value


class _HTTPConnection:
    def __init__(self, request: bytes):
        self.input = io.BytesIO(request)
        self.response = bytearray()
        self.timeout = None

    def makefile(self, mode, _buffering=None):
        assert mode == "rb"
        return self.input

    def sendall(self, value):
        self.response.extend(value)

    def settimeout(self, value):
        self.timeout = value


class _Logger:
    def debug(self, *_args):
        pass

    def info(self, *_args):
        pass


def test_finite_http_response_closes_connection_immediately():
    node = SimpleNamespace(
        health=lambda: (200, {"status": "ok"}),
        get_logger=lambda: _Logger(),
    )
    server = SimpleNamespace(node=node)
    connection = _HTTPConnection(
        b"GET /api/v1/health HTTP/1.1\r\nHost: localhost\r\n\r\n"
    )

    handler = Handler(connection, ("127.0.0.1", 12345), server)

    response = bytes(connection.response)
    assert response.startswith(b"HTTP/1.1 200 OK\r\n")
    assert b"\r\nConnection: close\r\n" in response
    assert handler.close_connection
    assert connection.timeout == 40.0


def test_sensor_detail_route_serves_the_dashboard(tmp_path):
    page = tmp_path / "index.html"
    page.write_text("<html>Vixel dashboard</html>")
    node = SimpleNamespace(static_file=page, get_logger=lambda: _Logger())
    connection = _HTTPConnection(
        b"GET /sensors/camera_test HTTP/1.1\r\nHost: localhost\r\n\r\n"
    )

    Handler(connection, ("127.0.0.1", 12345), SimpleNamespace(node=node))

    response = bytes(connection.response)
    assert response.startswith(b"HTTP/1.1 200 OK\r\n")
    assert b"Content-Type: text/html; charset=utf-8\r\n" in response
    assert response.endswith(b"<html>Vixel dashboard</html>")


def test_test_shot_detail_route_serves_the_dashboard(tmp_path):
    page = tmp_path / "index.html"
    page.write_text("<html>Vixel dashboard</html>")
    node = SimpleNamespace(static_file=page, get_logger=lambda: _Logger())
    connection = _HTTPConnection(
        b"GET /test-shots/capture_test HTTP/1.1\r\nHost: localhost\r\n\r\n"
    )

    Handler(connection, ("127.0.0.1", 12345), SimpleNamespace(node=node))

    response = bytes(connection.response)
    assert response.startswith(b"HTTP/1.1 200 OK\r\n")
    assert response.endswith(b"<html>Vixel dashboard</html>")


def test_saved_capture_image_is_served_only_for_recorded_sensor(tmp_path):
    capture_directory = tmp_path / "capture_test"
    capture_directory.mkdir()
    image = b"\x89PNG\r\n\x1a\nimage"
    (capture_directory / "camera_a.png").write_bytes(image)
    node = SimpleNamespace(
        lock=threading.RLock(),
        capture_records=[{
            "capture_id": "capture_test",
            "status": "complete",
            "directory": str(capture_directory),
            "saved_sensor_ids": ["camera_a"],
        }],
        get_logger=lambda: _Logger(),
    )
    connection = _HTTPConnection(
        b"GET /api/v1/captures/capture_test/images/camera_a HTTP/1.1\r\n"
        b"Host: localhost\r\n\r\n"
    )

    Handler(connection, ("127.0.0.1", 12345), SimpleNamespace(node=node))

    response = bytes(connection.response)
    assert response.startswith(b"HTTP/1.1 200 OK\r\n")
    assert b"Content-Type: image/png\r\n" in response
    assert response.endswith(image)


def test_saved_capture_image_rejects_path_traversal():
    node = SimpleNamespace(
        lock=threading.RLock(), capture_records=[], get_logger=lambda: _Logger()
    )
    connection = _HTTPConnection(
        b"GET /api/v1/captures/capture_test/images/%2E%2E HTTP/1.1\r\n"
        b"Host: localhost\r\n\r\n"
    )

    Handler(connection, ("127.0.0.1", 12345), SimpleNamespace(node=node))

    assert bytes(connection.response).startswith(b"HTTP/1.1 400 Bad Request\r\n")


def test_capture_timeout_returns_gateway_timeout_status():
    node = SimpleNamespace(
        record_capture=lambda _group, _body: (_ for _ in ()).throw(
            TimeoutError("cancellation requested")
        ),
        get_logger=lambda: _Logger(),
    )
    body = b"{}"
    request = (
        b"POST /api/v1/groups/front/capture HTTP/1.1\r\n"
        b"Host: localhost\r\nContent-Type: application/json\r\nContent-Length: 2\r\n\r\n"
        + body
    )
    connection = _HTTPConnection(request)

    Handler(connection, ("127.0.0.1", 12345), SimpleNamespace(node=node))

    assert bytes(connection.response).startswith(b"HTTP/1.1 504 Gateway Timeout\r\n")


def test_capture_session_http_endpoint_forwards_lease_request():
    captured = {}
    node = SimpleNamespace(
        acquire_capture_session=lambda body: captured.update(body) or {
            "success": True,
            "session": {"session_id": "session_1"},
        },
        get_logger=lambda: _Logger(),
    )
    body = b'{"target_kind":"group","target_ids":["front"]}'
    request = (
        b"POST /api/v1/capture-sessions HTTP/1.1\r\n"
        b"Host: localhost\r\nContent-Type: application/json\r\nContent-Length: 46\r\n\r\n"
        + body
    )
    connection = _HTTPConnection(request)

    Handler(connection, ("127.0.0.1", 12345), SimpleNamespace(node=node))

    assert bytes(connection.response).startswith(b"HTTP/1.1 201 Created\r\n")
    assert captured == {"target_kind": "group", "target_ids": ["front"]}


@pytest.mark.parametrize("host", [
    None, "localhost", "127.0.0.1:8080", "LOCALHOST:9090", "[::1]:8080",
])
def test_dashboard_and_scripts_pass_the_request_guard(host):
    origin = None if host is None else f"http://{host}"
    assert request_guard_error("GET", host, None, None) is None
    assert request_guard_error("POST", host, origin, "application/json") is None
    assert request_guard_error("PATCH", host, None, "application/json; charset=utf-8") is None


@pytest.mark.parametrize("host", [
    "attacker.example", "attacker.example:8080", "127.0.0.1.nip.io", "evil@127.0.0.1",
    "",
])
def test_dns_rebinding_host_is_refused(host):
    status, message = request_guard_error("GET", host, None, None)
    assert status == 403
    assert "Host" in message


@pytest.mark.parametrize("origin", [
    "https://attacker.example", "null", "http://localhost:3000", "file://",
])
def test_cross_origin_requests_are_refused(origin):
    status, message = request_guard_error("POST", "127.0.0.1:8080", origin, "application/json")
    assert status == 403
    assert "cross-origin" in message


@pytest.mark.parametrize("content_type", [
    None, "text/plain", "application/x-www-form-urlencoded", "multipart/form-data",
])
def test_mutations_without_a_json_body_type_are_refused(content_type):
    status, message = request_guard_error("POST", "localhost", None, content_type)
    assert status == 415
    assert "application/json" in message


def test_an_explicit_bind_address_is_also_a_valid_host():
    allowed = allowed_gateway_hosts("10.213.0.1")
    assert request_guard_error("GET", "10.213.0.1:8080", None, None, allowed) is None
    assert request_guard_error("GET", "10.213.0.1:8080", None, None) is not None
    assert allowed_gateway_hosts("0.0.0.0") == allowed_gateway_hosts("127.0.0.1")


def test_forged_cross_site_post_never_reaches_the_node():
    calls = []
    node = SimpleNamespace(
        record_capture=lambda group, body: calls.append(group),
        get_logger=lambda: _Logger(),
    )
    request = (
        b"POST /api/v1/groups/front/capture HTTP/1.1\r\n"
        b"Host: 127.0.0.1:8080\r\nOrigin: https://attacker.example\r\n"
        b"Content-Type: text/plain\r\nContent-Length: 2\r\n\r\n{}"
    )
    connection = _HTTPConnection(request)

    Handler(connection, ("127.0.0.1", 12345), SimpleNamespace(node=node))

    assert bytes(connection.response).startswith(b"HTTP/1.1 403 Forbidden\r\n")
    assert calls == []


def test_rebound_domain_cannot_read_the_api():
    node = SimpleNamespace(
        health=lambda: (200, {"status": "ok"}),
        get_logger=lambda: _Logger(),
    )
    connection = _HTTPConnection(
        b"GET /api/v1/health HTTP/1.1\r\nHost: attacker.example:8080\r\n\r\n"
    )

    Handler(connection, ("127.0.0.1", 12345), SimpleNamespace(node=node))

    response = bytes(connection.response)
    assert response.startswith(b"HTTP/1.1 403 Forbidden\r\n")
    assert b'"status":"ok"' not in response


def test_http_connection_limit_returns_503_without_starting_handler_thread():
    server = VixelHTTPServer.__new__(VixelHTTPServer)
    server._connection_slots = threading.BoundedSemaphore(1)
    assert server._connection_slots.acquire(blocking=False)
    request = _FakeRequest()
    closed = []
    server.shutdown_request = lambda value: closed.append(value)

    server.process_request(request, ("127.0.0.1", 12345))

    assert request.response.startswith(b"HTTP/1.1 503 Service Unavailable")
    assert b"connection limit" in request.response
    assert closed == [request]


def test_http_connection_slot_is_released_after_handler(monkeypatch):
    server = VixelHTTPServer.__new__(VixelHTTPServer)
    server._connection_slots = threading.BoundedSemaphore(1)
    assert server._connection_slots.acquire(blocking=False)
    monkeypatch.setattr(
        ThreadingHTTPServer,
        "process_request_thread",
        lambda _server, _request, _client_address: None,
    )

    server.process_request_thread(object(), ("127.0.0.1", 12345))

    assert server._connection_slots.acquire(blocking=False)


def test_only_successful_snapshot_polling_is_routine_traffic():
    path = "/api/v1/sensors/camera_ids_1/snapshot"
    assert is_routine_snapshot_request(path, 200)
    assert is_routine_snapshot_request(path, 304)
    assert is_routine_snapshot_request(path + ".jpg?cache=false", "200")
    assert not is_routine_snapshot_request(path, 404)
    assert not is_routine_snapshot_request("/api/v1/sensors", 200)
    assert not is_routine_snapshot_request(
        "/api/v1/sensors/camera_ids_1/stream", 200
    )


def test_known_sensor_json_fields_are_exposed_as_structured_values():
    sensor = SimpleNamespace(
        sensor_id="lucid_1", provider="lucid", kind="camera", vendor="LUCID",
        model="TRI032S-C", serial="1", mac_address="aa:bb", capabilities=["image"],
        catalog_state="archived", enrolled=False, online=False, managed=True,
        first_seen_at="2026-07-20T10:00:00+00:00",
        last_seen_at="2026-07-21T10:00:00+00:00", sighting_count=3,
        transport="gige", interface_name="enp7s0", current_address="192.168.2.11",
        network_id="camera_link_2", notes="spare",
        camera_profile="lucid_indoor",
        provider_settings_json='{"exposure_us":1200}',
        last_configuration_json='{"location_label":"front_left"}',
        changes_json='[{"timestamp":"2026-07-21T10:00:00+00:00"}]',
        replaced_by="",
    )

    value = known_sensor_to_dict(sensor)

    assert value["provider_settings"] == {"exposure_us": 1200}
    assert value["camera_profile"] == "lucid_indoor"
    assert value["last_configuration"]["location_label"] == "front_left"
    assert value["changes"][0]["timestamp"].startswith("2026-07-21")
