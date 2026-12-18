import asyncio
import json
import threading
from types import SimpleNamespace

import pytest
from rclpy.clock import Clock

from vixel_manager.manager_node import (
    InventoryManager,
    _provider_group_is_current,
    _runtime_sensor_is_ready,
)
from vixel_manager.camera_profiles import CameraProfileError
from vixel_manager.port_status import PortStatus
from vixel_manager.registry import RegistryError


def test_model_camera_profile_is_rejected_for_a_different_camera_model():
    manager = InventoryManager.__new__(InventoryManager)
    manager.camera_profiles = {
        "lucid_triton": {
            "scope": "model",
            "compatibility": {
                "vendor": "Lucid Vision Labs", "model": "TRI032S-C"
            },
        }
    }

    manager._validate_profile_for_sensor(
        "lucid_triton", {"vendor": "Lucid Vision Labs", "model": "TRI032S-C"}
    )
    with pytest.raises(CameraProfileError, match="not IDS U3-38J0XCP"):
        manager._validate_profile_for_sensor(
            "lucid_triton", {"vendor": "IDS", "model": "U3-38J0XCP"}
        )


def test_selected_managed_camera_profile_cannot_be_replaced(tmp_path):
    manager = InventoryManager.__new__(InventoryManager)
    manager.lock = threading.RLock()
    manager.generation = 1
    manager.managed_camera_profiles_file = str(tmp_path / "profiles.yaml")
    manager.camera_profiles = {
        "indoor": {
            "schema_version": 2,
            "name": "indoor",
            "description": "current",
            "scope": "portable",
            "compatibility": {"vendor": "", "model": ""},
            "settings": {"exposure_auto": "Continuous"},
            "source": "managed",
            "source_path": "",
        }
    }
    manager.registry = SimpleNamespace(inventory={
        "known_sensors": {"camera_a": {"camera_profile": "indoor"}}
    })
    request = SimpleNamespace(
        profile_json=json.dumps({
            "schema_version": 2,
            "name": "indoor",
            "scope": "portable",
            "settings": {"exposure_auto": "Off"},
        }),
        overwrite=True,
    )
    response = SimpleNamespace(success=False, message="", profile_json="")

    result = manager._upsert_camera_profile(request, response)

    assert result.success is False
    assert "cannot be replaced while selected by: camera_a" in result.message


def test_provider_group_status_must_match_requested_mode():
    status = SimpleNamespace(
        operating_mode="preview", member_ids=["left", "right"],
        requested_capture_interval_ms=0,
    )

    assert not _provider_group_is_current(status, ["left", "right"], "capture")
    assert _provider_group_is_current(status, ["right", "left"], "preview")
    assert not _provider_group_is_current(
        status, ["right", "left"], "preview", 200
    )


def test_provider_group_accepts_shared_faster_camera_cadence():
    status = SimpleNamespace(
        operating_mode="capture", member_ids=["left", "right"],
        requested_capture_interval_ms=250,
    )

    assert _provider_group_is_current(status, ["left", "right"], "capture", 500)
    assert not _provider_group_is_current(status, ["left", "right"], "capture", 200)


def test_idle_selection_accepts_cameras_active_for_an_overlapping_selection():
    status = SimpleNamespace(
        operating_mode="capture", member_ids=["left", "right"],
        requested_capture_interval_ms=250,
    )

    assert _provider_group_is_current(status, ["left", "right"], "idle", 0)


def test_overlapping_groups_aggregate_sensor_mode_and_cadence():
    class Publisher:
        def __init__(self):
            self.messages = []

        def publish(self, message):
            self.messages.append(message)

    manager = InventoryManager.__new__(InventoryManager)
    manager.registry = SimpleNamespace(
        inventory={
            "sync_groups": {
                "all": {"members": ["left", "right"], "missing_policy": "strict"},
                "front": {"members": ["left"], "missing_policy": "strict"},
                "back": {"members": ["right"], "missing_policy": "strict"},
            },
        },
        machine={
            "managed_networks": {
                "left_link": {"approved": True},
                "right_link": {"approved": True},
                "spare_link": {"approved": True},
            },
            "providers": {"genicam": {"imaging": {}}},
            "defaults": {"preview_rate_hz": 2.0},
        },
    )
    snapshot = {
        "sensors": {
            "left": {
                "provider": "genicam", "kind": "camera", "serial": "1",
                "network_id": "left_link", "enabled": True,
            },
            "right": {
                "provider": "genicam", "kind": "camera", "serial": "2",
                "network_id": "right_link", "enabled": True,
            },
            "spare": {
                "provider": "genicam", "kind": "camera", "serial": "3",
                "network_id": "spare_link", "enabled": True,
            },
        },
        "known_sensors": {},
        "sync_groups": manager.registry.inventory["sync_groups"],
    }
    manager.group_modes = {"all": "idle", "front": "capture", "back": "capture"}
    manager.group_capture_intervals = {"all": 0, "front": 250, "back": 500}
    manager.default_group_mode = "idle"
    manager.default_sensor_mode = "idle"
    manager.sensor_modes = {}
    manager.capture_sessions = {
        "test-shot": {
            "target_kind": "sensor",
            "sensor_ids": ["left"],
            "group_ids": [],
        }
    }
    manager.lock = threading.RLock()
    manager.camera_profiles = {}
    manager.generation = 4
    manager._clock = Clock()
    publisher = Publisher()
    manager.assignment_publishers = {"genicam": publisher}
    manager._runtime_provider = lambda sensor: sensor["provider"]

    manager._publish_assignments(snapshot)

    assignments = {
        assignment.sensor_id: assignment
        for assignment in publisher.messages[0].assignments
    }
    assert assignments["left"].capture_group_ids == ["front"]
    assert assignments["right"].capture_group_ids == ["back"]
    assert assignments["left"].capture_group_missing_policies == ["strict"]
    assert assignments["left"].operating_mode == "capture"
    assert assignments["right"].operating_mode == "capture"
    assert assignments["left"].requested_capture_interval_ms == 250
    assert assignments["right"].requested_capture_interval_ms == 500
    assert assignments["left"].capture_reserved is True
    assert assignments["right"].capture_reserved is False
    assert manager._mode_for_sensor("left") == "capture"
    assert assignments["spare"].capture_group_ids == []
    assert assignments["spare"].operating_mode == "idle"
    assert json.loads(assignments["spare"].provider_settings_json)["trigger_source"] == "Action0"

    manager.group_modes = {"all": "preview", "front": "preview", "back": "preview"}
    manager.capture_sessions = {}
    manager._publish_assignments(snapshot)
    preview_assignments = {
        assignment.sensor_id: assignment
        for assignment in publisher.messages[1].assignments
    }
    assert preview_assignments["left"].capture_group_ids == ["all", "front"]
    assert preview_assignments["right"].capture_group_ids == ["all", "back"]
    assert preview_assignments["left"].operating_mode == "preview"


def test_prepare_capture_groups_acquires_a_session_without_mutating_baseline_modes():
    manager = InventoryManager.__new__(InventoryManager)
    manager.registry = SimpleNamespace(inventory={
        "sync_groups": {
            "front": {"members": ["left"]},
            "back": {"members": ["right"]},
        },
        "sensors": {"left": {}, "right": {}},
    })
    manager.group_modes = {"front": "idle", "back": "preview"}
    manager.group_capture_intervals = {"front": 0, "back": 0}
    manager.default_group_mode = "idle"
    manager.generation = 7
    manager.lock = threading.RLock()
    manager.capture_sessions = {}
    manager.capture_session_generation = 1
    manager.capture_session_ttl_sec = 15.0
    published = []
    manager._publish_state = lambda: published.append(True)
    request = SimpleNamespace(
        group_ids=["front", "back"], interval_ms=200, owner_id="operation_1"
    )
    response = SimpleNamespace(accepted=False, message="", session_id="")

    result = manager._prepare_capture_groups(request, response)

    assert result.accepted is True
    assert manager.group_modes == {"front": "idle", "back": "preview"}
    assert manager.group_capture_intervals == {"front": 0, "back": 0}
    session = manager.capture_sessions[result.session_id]
    assert session["owner_id"] == "operation_1"
    assert session["group_ids"] == ["front", "back"]
    assert session["sensor_ids"] == ["left", "right"]
    assert manager._requested_group_mode("front") == "capture"
    assert manager._requested_group_interval("front") == 200
    assert manager.generation == 8
    assert published == [True]
    manager._drop_capture_session(result.session_id)
    assert manager._requested_group_mode("front") == "idle"
    assert manager._requested_group_mode("back") == "preview"


def test_direct_sensor_session_temporarily_requests_capture_mode():
    manager = InventoryManager.__new__(InventoryManager)
    manager.registry = SimpleNamespace(inventory={"sync_groups": {}})
    manager.sensor_modes = {}
    manager.default_sensor_mode = "idle"
    manager.lock = threading.RLock()
    manager.capture_sessions = {
        "session_test": {
            "target_kind": "sensor",
            "sensor_ids": ["camera_a"],
            "group_ids": [],
        }
    }

    assert manager._mode_for_sensor("camera_a") == "capture"
    manager.capture_sessions.clear()
    assert manager._mode_for_sensor("camera_a") == "idle"


def test_exclusive_test_session_rejects_overlapping_capture_owners():
    manager = InventoryManager.__new__(InventoryManager)
    manager.registry = SimpleNamespace(inventory={
        "sync_groups": {
            "front": {"members": ["left", "right"]},
            "all": {"members": ["left", "right", "rear"]},
        },
        "sensors": {"left": {}, "right": {}, "rear": {}},
    })
    manager.lock = threading.RLock()
    manager.capture_sessions = {}
    manager.capture_session_generation = 1
    manager.capture_session_ttl_sec = 15.0
    manager.generation = 1

    manager._create_capture_session("front-controller", "group", ["front"], 250, False)
    manager._create_capture_session("all-controller", "group", ["all"], 500, False)

    with pytest.raises(RegistryError, match="cameras are busy"):
        manager._create_capture_session("dashboard-test", "group", ["front"], 0, True)


def test_capture_readiness_wait_yields_through_ros_sleep():
    manager = InventoryManager.__new__(InventoryManager)
    manager.registry = SimpleNamespace(inventory={
        "sync_groups": {}, "sensors": {"camera_a": {}},
    })
    manager.lock = threading.RLock()
    manager.capture_sessions = {}
    manager.capture_session_generation = 1
    manager.capture_session_ttl_sec = 15.0
    manager.generation = 1
    session = manager._create_capture_session(
        "dashboard-test", "sensor", ["camera_a"], 0, True
    )
    manager.runtime = {
        "camera_a": SimpleNamespace(
            online=True, operating_mode="preview", capture_ready=False
        )
    }
    pauses = []

    async def ros_sleep(seconds):
        pauses.append(seconds)
        manager.runtime["camera_a"].operating_mode = "capture"
        manager.runtime["camera_a"].capture_ready = True

    manager._ros_sleep = ros_sleep

    asyncio.run(manager._wait_capture_target_ready(
        "sensor", "camera_a", session["session_id"], timeout_sec=0.5
    ))

    assert pauses == [0.1]


def settings_manager():
    manager = InventoryManager.__new__(InventoryManager)
    manager.lock = threading.RLock()
    manager.generation = 1
    manager.settings_applying = set()
    manager.pending_camera_settings = {}
    saved = []
    manager.registry = SimpleNamespace(
        inventory={
            "sensors": {"camera_a": {"vendor": "", "model": ""}},
            "known_sensors": {"camera_a": {}},
        },
        update_known_sensor=lambda sensor_id, values: saved.append((sensor_id, values)),
    )
    manager._cameras_capture_owned = lambda _sensor_ids: False
    manager._validate_profile_for_sensor = lambda _profile, _sensor: None
    manager._publish_state = lambda: None
    manager.runtime = {
        "camera_a": SimpleNamespace(
            online=True, applied_settings_json='{"camera_profile": ""}', last_error=""
        )
    }
    request = SimpleNamespace(
        sensor_id="camera_a",
        provider_settings_json='{"exposure_auto": "Off"}',
        camera_profile="",
        allow_offline=False,
    )
    response = SimpleNamespace(
        success=False, message="", effective_settings_json="", rolled_back=False
    )
    return manager, saved, request, response


def lock_is_free_for_other_threads(lock) -> bool:
    result = []

    def probe():
        acquired = lock.acquire(blocking=False)
        result.append(acquired)
        if acquired:
            lock.release()

    thread = threading.Thread(target=probe)
    thread.start()
    thread.join()
    return result[0]


def test_camera_settings_wait_yields_the_executor_and_the_lock():
    manager, saved, request, response = settings_manager()
    pauses = []
    lock_free = []

    async def ros_sleep(seconds):
        # While the apply waits, runtime updates (other callbacks) must be able
        # to run: neither the thread (await) nor the manager lock may be held.
        pauses.append(seconds)
        lock_free.append(lock_is_free_for_other_threads(manager.lock))
        manager.runtime["camera_a"].applied_settings_json = json.dumps(
            {"camera_profile": "", "exposure_auto": "Off"}
        )

    manager._ros_sleep = ros_sleep

    result = asyncio.run(manager._apply_camera_settings(request, response))

    assert result.success, result.message
    assert result.message == "camera settings applied and saved"
    assert pauses == [0.25]
    assert lock_free == [True]
    assert saved == [("camera_a", {"camera_profile": "", "provider_settings": {
        "exposure_auto": "Off"
    }})]
    assert manager.settings_applying == set()
    assert manager.pending_camera_settings == {}


def test_camera_settings_provider_error_rolls_back():
    manager, saved, request, response = settings_manager()

    async def ros_sleep(_seconds):
        manager.runtime["camera_a"].last_error = "GenICam write failed"

    manager._ros_sleep = ros_sleep

    result = asyncio.run(manager._apply_camera_settings(request, response))

    assert not result.success
    assert result.rolled_back
    assert result.message == "GenICam write failed; previous settings restored"
    assert saved == []
    assert manager.settings_applying == set()


def test_runtime_sensor_from_previous_mode_is_not_ready():
    sensor = SimpleNamespace(
        online=True, operating_mode="preview", capture_ready=False
    )

    assert not _runtime_sensor_is_ready(sensor, "capture")
    assert _runtime_sensor_is_ready(sensor, "preview")
    assert not _runtime_sensor_is_ready(None, "capture")


def test_runtime_capture_sensor_waits_until_pipeline_is_prepared():
    sensor = SimpleNamespace(
        online=True, operating_mode="capture", capture_ready=False
    )

    assert not _runtime_sensor_is_ready(sensor, "capture")
    sensor.capture_ready = True
    assert _runtime_sensor_is_ready(sensor, "capture")


def test_port_reports_address_conflict_when_another_interface_uses_its_subnet():
    manager = InventoryManager.__new__(InventoryManager)
    manager._clock = Clock()
    manager.observations = {}
    manager.registry = SimpleNamespace(
        port_mode=lambda _network_id: "direct",
        port_capacity=lambda _network_id: 1,
    )
    status = PortStatus(
        present=True,
        actual_mac="02:00:00:00:00:02",
        link_up=True,
        addresses=("10.213.0.1/24",),
        profile_configured=True,
        conflicts=("wlp2s0 10.213.0.57/24",),
    )

    message = manager._managed_port_message(
        "camera_link_0",
        {
            "interface": "enp7s0",
            "interface_mac": "02:00:00:00:00:02",
            "approved": True,
            "host_cidr": "10.213.0.1/24",
        },
        snapshot={"sensors": {}},
        port_status=status,
    )

    assert message.lifecycle_state == "address_conflict"
    assert message.configured and message.link_up
    assert "10.213.0.0/24 is also used by wlp2s0 10.213.0.57/24" in message.last_error


def test_online_sensor_uses_probed_runtime_capabilities():
    manager = InventoryManager.__new__(InventoryManager)
    manager.registry = SimpleNamespace(
        machine={
            "managed_networks": {"camera_link": {"approved": True}},
        }
    )
    manager.camera_backend = "genicam"
    manager._clock = Clock()
    manager.runtime = {
        "camera_ids": SimpleNamespace(
            online=True,
            lifecycle_state="capture",
            capabilities=[
                "image", "software_capture", "software_trigger",
                "ptp_clock_available", "unsynchronized_group_capture",
            ],
            current_address="192.168.8.11",
            interface_name="enp15s0",
            last_error="",
            status_detail="Software-triggered capture; exposure not synchronized",
            applied_settings_json="{}",
            capture_ready=True,
            stream_health_state="healthy",
            stream_completed_buffers=1,
            stream_failed_buffers=0,
            stream_underruns=0,
            stream_resent_packets=0,
            stream_missing_packets=0,
            stream_restart_count=0,
            model="GV-504xFA-C",
            mac_address="00:11:22:33:44:55",
        )
    }
    manager.observations = {}
    manager._groups_for_sensor = lambda _sensor_id: []
    manager._mode_for_sensor = lambda _sensor_id: "capture"
    record = {
        "provider": "genicam",
        "kind": "camera",
        "vendor": "IDS",
        "model": "GV-504xFA-C",
        "serial": "4103768430",
        "mac_address": "00:11:22:33:44:55",
        "network_id": "camera_link",
        "capabilities": ["image", "software_capture", "ptp_scheduled_action"],
    }

    message = manager._sensor_message("camera_ids", record)

    assert message.capabilities == manager.runtime["camera_ids"].capabilities
    assert "ptp_scheduled_action" not in message.capabilities


def test_unapproved_network_is_visible_but_not_managed():
    manager = InventoryManager.__new__(InventoryManager)
    manager.registry = SimpleNamespace(machine={
        "managed_networks": {
            "spare": {
                "interface": "enp8s0",
                "host_cidr": "192.168.8.1/24",
                "approved": False,
            }
        }
    })
    observation = {
        "interface_name": "enp8s0",
        "current_address": "192.168.8.20",
    }

    assert manager._configured_network_for_observation(observation) == "spare"
    assert manager._network_for_observation(observation) == ""


def test_group_capture_proxy_awaits_provider_without_blocking_executor_thread():
    provider_response = SimpleNamespace(success=True)
    captured = {}

    async def call_async(request):
        captured["request"] = request
        await asyncio.sleep(0)
        return provider_response

    client = SimpleNamespace(
        wait_for_service=lambda timeout_sec: True,
        call_async=call_async,
    )
    manager = InventoryManager.__new__(InventoryManager)
    manager.registry = SimpleNamespace(inventory={
        "sync_groups": {
            "front": {
                "members": ["left", "right"],
                "missing_policy": "strict",
                "provider": "genicam",
            }
        }
    })
    manager.capture_sessions = {
        "session_1": {
            "session_id": "session_1", "group_ids": ["front"],
            "sensor_ids": ["left", "right"], "expires_monotonic": 9999999999.0,
        }
    }
    manager.capture_session_ttl_sec = 15.0
    manager.lock = threading.RLock()
    manager.capture_clients = {"genicam": client}
    manager._runtime_group_provider = lambda _group: "genicam"

    result = asyncio.run(manager._request_capture(
        "group", "front", "capture_1", session_id="session_1", trigger_only=False
    ))

    assert result is provider_response
    assert captured["request"].request_id == "capture_1"
    assert captured["request"].member_ids == ["left", "right"]
