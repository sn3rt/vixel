import os
import pathlib
import threading

import pytest
import yaml

from vixel_manager.registry import (
    INVENTORY_SCHEMA_VERSION,
    Registry,
    RegistryError,
    prepare_inventory_path,
    resolve_inventory_path,
    stable_sensor_id,
    validate_machine,
)

# Root ignores directory permissions (CI runs tests as root in a container).
needs_permission_checks = pytest.mark.skipif(
    os.geteuid() == 0, reason="root bypasses directory permissions"
)


MACHINE = {
    "schema_version": 1,
    "managed_networks": {
        "left": {
            "interface": "enp7s0",
            "interface_mac": "02:00:00:00:00:02",
            "approved": True,
            "auto_enroll": True,
            "mode": "direct",
            "host_cidr": "192.168.2.1/24",
            "address_pool": {"start": "192.168.2.10", "end": "192.168.2.20"},
            "legacy_role": "front_left",
            "legacy_address": "192.168.2.11",
        },
        "switch": {
            "interface": "enp10s0",
            "interface_mac": "02:00:00:00:00:03",
            "approved": True,
            "mode": "switched",
            "host_cidr": "192.168.3.1/24",
            "address_pool": {"start": "192.168.3.10", "end": "192.168.3.20"},
        },
    },
    "providers": {"lucid": {}},
}


def write_yaml(path: pathlib.Path, value):
    path.write_text(yaml.safe_dump(value, sort_keys=False), encoding="utf-8")


def make_registry(tmp_path):
    machine = tmp_path / "machine.yaml"
    inventory = tmp_path / "inventory.yaml"
    write_yaml(machine, MACHINE)
    return Registry(str(machine), str(inventory)), inventory


def test_missing_machine_configuration_has_actionable_error(tmp_path):
    with pytest.raises(RegistryError, match="copy machine.example.yaml"):
        Registry(str(tmp_path / "missing.yaml"), str(tmp_path / "inventory.yaml"))


def observation(serial="TEST0001"):
    return {
        "provider": "lucid",
        "kind": "camera",
        "vendor": "LUCID",
        "model": "TRI032S-C",
        "serial": serial,
        "mac_address": "020000000011",
        "capabilities": ["image", "jpeg_preview"],
    }


def test_stable_sensor_id_is_ros_safe():
    assert stable_sensor_id("LUCID", "23-23 01") == "lucid_23_23_01"


def test_registry_enrolls_allocates_and_writes_atomically(tmp_path):
    registry, inventory_path = make_registry(tmp_path)
    allocation = registry.allocate("left")
    assert allocation.address == "192.168.2.10"
    sensor_id = registry.enroll(observation(), allocation, "Crop camera", "front_left")
    assert sensor_id == "lucid_test0001"
    loaded = yaml.safe_load(inventory_path.read_text(encoding="utf-8"))
    assert loaded["sensors"][sensor_id]["location_label"] == "front_left"


def test_direct_network_maximum_and_duplicate_addresses_are_rejected(tmp_path):
    registry, _ = make_registry(tmp_path)
    registry.enroll(observation("A"), registry.allocate("left"), "A", "unknown")
    with pytest.raises(RegistryError, match="max_devices"):
        registry.allocate("left")


def test_switch_mode_unlocks_the_configured_pool(tmp_path):
    registry, _ = make_registry(tmp_path)
    registry.enroll(observation("A"), registry.allocate("left"), "A", "unknown")
    registry.set_port_mode("left", "switched")
    second = registry.allocate("left")
    assert second.address == "192.168.2.11"


def test_replacement_transfers_slot_metadata_and_group_membership(tmp_path):
    registry, _ = make_registry(tmp_path)
    original = registry.enroll(
        observation("A"), registry.allocate("left"), "Front camera", "front_left"
    )
    registry.upsert_group(
        "pair", "lucid", [original], "strict", "Software", 2.0, original
    )
    replacement = registry.replace_sensor(original, observation("B"))
    assert replacement == "lucid_b"
    record = registry.inventory["sensors"][replacement]
    assert record["assigned_address"] == "192.168.2.10"
    assert record["location_label"] == "front_left"
    assert registry.inventory["sync_groups"]["pair"]["members"] == [replacement]
    assert registry.inventory["sync_groups"]["pair"]["preferred_master_id"] == ""
    assert registry.inventory["sync_groups"]["pair"]["trigger_source"] == "Action0"
    retired = registry.inventory["known_sensors"][original]
    assert retired["catalog_state"] == "retired"
    assert retired["replaced_by"] == replacement


def test_sensor_can_belong_to_multiple_capture_groups(tmp_path):
    registry, _ = make_registry(tmp_path)
    sensor_id = registry.enroll(
        observation(), registry.allocate("switch"), "Camera", "unknown"
    )
    registry.upsert_group(
        "group_a", "lucid", [sensor_id], "strict", "Software", 2.0, ""
    )
    registry.upsert_group(
        "group_b", "lucid", [sensor_id], "degraded", "Software", 1.0, ""
    )

    assert registry.inventory["sync_groups"]["group_a"]["members"] == [sensor_id]
    assert registry.inventory["sync_groups"]["group_b"]["members"] == [sensor_id]


def test_pc_is_always_group_ptp_master(tmp_path):
    registry, _ = make_registry(tmp_path)
    sensor_id = registry.enroll(
        observation(), registry.allocate("switch"), "Camera", "unknown"
    )
    registry.upsert_group(
        "group_a", "lucid", [sensor_id], "strict", "Software", 2.0,
        "lucid_missing"
    )
    assert registry.inventory["sync_groups"]["group_a"]["preferred_master_id"] == ""
    assert registry.inventory["sync_groups"]["group_a"]["trigger_source"] == "Action0"


def test_existing_group_is_migrated_to_ptp_action(tmp_path):
    registry, _ = make_registry(tmp_path)
    sensor_id = registry.enroll(
        observation(), registry.allocate("switch"), "Camera", "unknown"
    )
    registry.inventory["sync_groups"]["legacy"] = {
        "provider": "lucid",
        "members": [sensor_id],
        "missing_policy": "strict",
        "preview_rate_hz": 2.0,
        "preferred_master_id": "",
    }
    registry.save()
    assert registry.inventory["sync_groups"]["legacy"]["trigger_source"] == "Action0"
    registry.upsert_group(
        "legacy", "lucid", [sensor_id], "strict", "Line0", 2.0, ""
    )
    assert registry.inventory["sync_groups"]["legacy"]["trigger_source"] == "Action0"


def test_legacy_import_ignores_placeholders(tmp_path):
    machine_path = tmp_path / "machine.yaml"
    inventory_path = tmp_path / "inventory.yaml"
    legacy_path = tmp_path / "legacy.yaml"
    write_yaml(machine_path, MACHINE)
    write_yaml(legacy_path, {
        "camera_model": "TRI032S",
        "cameras": {
            "front_left": {
                "serial": "TEST0001",
                "calibration_url": "package://vixel/front_left.yaml",
            },
            "rear_left": {"serial": "REPLACE_REAR_LEFT_SERIAL"},
        },
    })
    registry = Registry(str(machine_path), str(inventory_path), str(legacy_path))
    assert list(registry.inventory["sensors"]) == ["lucid_test0001"]
    sensor = registry.inventory["sensors"]["lucid_test0001"]
    assert sensor["assigned_address"] == "192.168.2.11"


def test_overlapping_managed_networks_are_rejected():
    broken = yaml.safe_load(yaml.safe_dump(MACHINE))
    broken["managed_networks"]["switch"]["host_cidr"] = "192.168.2.2/24"
    broken["managed_networks"]["switch"]["address_pool"] = {
        "start": "192.168.2.30",
        "end": "192.168.2.40",
    }
    with pytest.raises(RegistryError, match="overlaps"):
        validate_machine(broken)


@needs_permission_checks
def test_inventory_path_prefers_an_existing_file_even_when_read_only(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    system = tmp_path / "var-lib-vixel"
    system.mkdir()
    inventory = system / "inventory.yaml"
    inventory.write_text("schema_version: 3\n", encoding="utf-8")
    system.chmod(0o555)
    try:
        # Every reader resolves the existing file; only the manager writes, and
        # it now refuses clearly instead of forking to an empty inventory.
        assert resolve_inventory_path(str(inventory)) == str(inventory)
        with pytest.raises(RegistryError, match="is not writable"):
            prepare_inventory_path(str(inventory))
    finally:
        system.chmod(0o755)


def test_inventory_path_uses_a_creatable_location(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    creatable = tmp_path / "new/vixel/inventory.yaml"
    assert resolve_inventory_path(str(creatable)) == str(creatable)
    prepare_inventory_path(str(creatable))
    assert creatable.parent.is_dir()


@needs_permission_checks
def test_inventory_path_falls_back_only_when_it_cannot_be_created(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    locked = tmp_path / "locked"
    locked.mkdir()
    locked.chmod(0o555)
    try:
        assert resolve_inventory_path(str(locked / "vixel/inventory.yaml")) == str(
            tmp_path / "state/vixel/inventory.yaml"
        )
    finally:
        locked.chmod(0o755)


def test_packet_size_defaults_to_the_link_mtu():
    machine = yaml.safe_load(yaml.safe_dump(MACHINE))
    machine["managed_networks"]["left"]["mtu"] = 1500

    validated = validate_machine(machine)

    assert validated["managed_networks"]["left"]["packet_size"] == 1500
    assert validated["managed_networks"]["switch"]["packet_size"] == 9000


def test_packet_size_above_mtu_is_rejected():
    broken = yaml.safe_load(yaml.safe_dump(MACHINE))
    broken["managed_networks"]["left"]["mtu"] = 1500
    broken["managed_networks"]["left"]["packet_size"] = 9000
    with pytest.raises(RegistryError, match="packet_size 9000 exceeds its mtu 1500"):
        validate_machine(broken)


@pytest.mark.parametrize("approved", [None, "false", 0, 1, [], {}])
def test_managed_network_approval_must_be_an_explicit_boolean(approved):
    broken = yaml.safe_load(yaml.safe_dump(MACHINE))
    if approved is None:
        broken["managed_networks"]["left"].pop("approved")
    else:
        broken["managed_networks"]["left"]["approved"] = approved
    with pytest.raises(RegistryError, match="approved must be an explicit boolean"):
        validate_machine(broken)


def test_unapproved_network_cannot_allocate_camera_addresses():
    machine = validate_machine(MACHINE)
    machine["managed_networks"]["left"]["approved"] = False
    registry = Registry.__new__(Registry)
    registry.lock = threading.RLock()
    registry.machine = machine
    registry.inventory = {"sensors": {}, "port_modes": {}}

    with pytest.raises(RegistryError, match="is not approved"):
        registry.allocate("left")


def test_legacy_lucid_provider_is_migrated_in_memory():
    machine = validate_machine(MACHINE)
    assert "lucid" not in machine["providers"]
    imaging = machine["providers"]["genicam"]["imaging"]
    assert imaging["pixel_format"] == "BGR8"
    assert imaging["use_max_width"] is True
    assert imaging["use_max_height"] is True
    assert imaging["exposure_auto"] == "Continuous"
    assert imaging["exposure_time_us"] == 1000.0
    assert imaging["gain_auto"] == "Continuous"
    assert imaging["gain_db"] == 0.0
    assert imaging["frame_rate_hz"] == 10.0
    assert "exposure_auto_limit_auto" not in imaging
    assert "exposure_auto_upper_us" not in imaging
    assert "gain_auto_upper_db" not in imaging
    assert "auto_brightness_target" not in imaging
    assert "metering_rate_hz" not in imaging
    assert machine["managed_networks"]["left"]["packet_delay"] == 50000


def test_explicit_genicam_imaging_defaults_are_preserved():
    configured = yaml.safe_load(yaml.safe_dump(MACHINE))
    configured["providers"] = {
        "genicam": {
            "imaging": {
                "exposure_auto_limit_auto": True,
                "exposure_auto_upper_us": 25000.0,
                "gain_auto_upper_db": 8.0,
                "auto_brightness_target": 45.0,
                "metering_rate_hz": 1.0,
            }
        }
    }

    imaging = validate_machine(configured)["providers"]["genicam"]["imaging"]

    assert imaging["exposure_auto_limit_auto"] is True
    assert imaging["exposure_auto_upper_us"] == 25000.0
    assert imaging["gain_auto_upper_db"] == 8.0
    assert imaging["auto_brightness_target"] == 45.0
    assert imaging["metering_rate_hz"] == 1.0


def test_recording_configuration_gets_safe_defaults():
    machine = validate_machine(MACHINE)
    assert machine["recording"]["root_directory"] == "/var/lib/vixel/captures"
    assert machine["recording"]["minimum_free_bytes"] == 5 * 1024 * 1024 * 1024
    assert machine["recording"]["capture_timeout_ms"] == 10000
    assert machine["recording"]["operation_history_limit"] == 100
    assert machine["recording"]["operation_capture_id_limit"] == 100
    assert machine["recording"]["max_active_operations"] == 64
    assert machine["camera_profiles"] == {
        "directory": "/etc/vixel/camera-profiles",
        "managed_file": "/var/lib/vixel/camera-profiles.yaml",
    }


def test_invalid_recording_configuration_is_rejected():
    broken = yaml.safe_load(yaml.safe_dump(MACHINE))
    broken["recording"] = {"recent_limit": 0}
    with pytest.raises(RegistryError, match="recent_limit"):
        validate_machine(broken)


@pytest.mark.parametrize(
    "key,value",
    [
        ("operation_history_limit", 0),
        ("operation_capture_id_limit", 1001),
        ("max_active_operations", 257),
    ],
)
def test_invalid_operation_limits_are_rejected(key, value):
    broken = yaml.safe_load(yaml.safe_dump(MACHINE))
    broken["recording"] = {key: value}
    with pytest.raises(RegistryError, match=key):
        validate_machine(broken)


def test_v1_inventory_is_migrated_with_backup(tmp_path):
    machine_path = tmp_path / "machine.yaml"
    inventory_path = tmp_path / "inventory.yaml"
    write_yaml(machine_path, MACHINE)
    write_yaml(inventory_path, {
        "schema_version": 1,
        "sensors": {
            "lucid_test0001": {
                **observation(),
                "enabled": True,
                "display_name": "Front",
                "location_label": "front",
                "pose": None,
                "calibration_url": "package://front.yaml",
                "network_id": "left",
                "assigned_address": "192.168.2.10",
            }
        },
        "sync_groups": {},
        "port_modes": {},
        "retired_sensors": {
            "lucid_old": {
                **observation("old"),
                "retired_at": "2026-01-01T00:00:00+00:00",
                "replaced_by": "lucid_test0001",
            }
        },
        "history": [],
    })

    registry = Registry(str(machine_path), str(inventory_path))

    assert registry.inventory["schema_version"] == INVENTORY_SCHEMA_VERSION
    assert registry.inventory["known_sensors"]["lucid_test0001"]["catalog_state"] == "enrolled"
    assert registry.inventory["known_sensors"]["lucid_old"]["catalog_state"] == "retired"
    assert yaml.safe_load(inventory_path.with_suffix(".yaml.bak").read_text())["schema_version"] == 1


def test_observations_create_catalogue_and_keep_bounded_changes(tmp_path):
    registry, _ = make_registry(tmp_path)
    observed = {**observation(), "transport": "gige", "interface_name": "enp7s0",
                "current_address": "192.168.2.11"}
    assert registry.record_observation(
        observed, "left", True, new_session=True, checkpoint=True,
        timestamp="2026-07-21T10:00:00+00:00"
    )
    sensor_id = "lucid_test0001"
    known = registry.inventory["known_sensors"][sensor_id]
    assert known["catalog_state"] == "observed"
    assert known["sighting_count"] == 1
    assert known["latest_observation"]["managed"] is True

    for index in range(60):
        changed = {**observed, "current_address": f"192.168.2.{20 + index}"}
        registry.record_observation(
            changed, "left", True, new_session=False, checkpoint=False,
            timestamp=f"2026-07-21T10:{index:02d}:00+00:00"
        )
    assert len(known["changes"]) == 50


def test_archive_requires_explicit_reenrollment_and_purge_is_guarded(tmp_path):
    registry, _ = make_registry(tmp_path)
    sensor_id = registry.enroll(
        observation(), registry.allocate("left"), "Front camera", "front_left"
    )
    with pytest.raises(RegistryError, match="archived"):
        registry.purge_known_sensor(sensor_id)

    registry.forget(sensor_id)
    known = registry.inventory["known_sensors"][sensor_id]
    assert known["catalog_state"] == "archived"
    assert known["last_configuration"]["location_label"] == "front_left"

    registry.enroll(observation(), registry.allocate("left"), "Front camera", "front_left")
    assert registry.inventory["known_sensors"][sensor_id]["catalog_state"] == "enrolled"
    registry.forget(sensor_id)
    registry.purge_known_sensor(sensor_id)
    assert sensor_id not in registry.inventory["known_sensors"]


def test_archive_requires_removing_sensor_from_sync_groups_first(tmp_path):
    registry, _ = make_registry(tmp_path)
    sensor_id = registry.enroll(
        observation(), registry.allocate("left"), "Front camera", "front_left"
    )
    registry.upsert_group(
        "front", "lucid", [sensor_id], "strict", "Action0", 2.0, ""
    )

    with pytest.raises(RegistryError, match="remove it from those groups"):
        registry.forget(sensor_id)

    assert sensor_id in registry.inventory["sensors"]
    assert registry.inventory["sync_groups"]["front"]["members"] == [sensor_id]


def test_known_sensor_notes_and_provider_settings_round_trip(tmp_path):
    registry, inventory_path = make_registry(tmp_path)
    registry.record_observation(
        observation(), "", False, new_session=True, checkpoint=True,
        timestamp="2026-07-21T10:00:00+00:00"
    )
    registry.save()
    registry.update_known_sensor("lucid_test0001", {
        "notes": "Spare camera",
        "camera_profile": "indoor_auto",
        "provider_settings": {"exposure_us": 1200},
    })

    reloaded = Registry(str(registry.machine_path), str(inventory_path))
    known = reloaded.inventory["known_sensors"]["lucid_test0001"]
    assert known["notes"] == "Spare camera"
    assert known["camera_profile"] == "indoor_auto"
    assert known["provider_settings"] == {"exposure_us": 1200}


def test_genicam_backend_preserves_existing_lucid_identity_and_metadata(tmp_path):
    registry, _ = make_registry(tmp_path)
    sensor_id = registry.enroll(
        observation(), registry.allocate("left"), "Front crop camera", "front_left"
    )
    registry.update_known_sensor(sensor_id, {
        "notes": "Keep this identity across backend migration",
        "provider_settings": {"exposure_us": 1500},
    })
    generic = {
        **observation(),
        "provider": "genicam",
        "vendor": "Lucid Vision Labs",
        "mac_address": "02:00:00:00:00:11",
    }

    assert registry.sensor_id_for_observation(generic) == sensor_id
    registry.record_observation(
        generic, "left", True, new_session=True, checkpoint=True,
        timestamp="2026-07-22T10:00:00+00:00",
    )

    known = registry.inventory["known_sensors"][sensor_id]
    assert known["notes"] == "Keep this identity across backend migration"
    assert known["provider_settings"] == {"exposure_us": 1500}
    assert known["last_provider"] == "genicam"
    assert registry.inventory["sensors"][sensor_id]["location_label"] == "front_left"


def test_new_genicam_camera_gets_vendor_neutral_camera_id(tmp_path):
    registry, _ = make_registry(tmp_path)
    generic = {
        **observation("new-1"),
        "provider": "genicam",
        "vendor": "IDS Imaging",
        "mac_address": "aa:bb:cc:dd:ee:ff",
    }
    assert registry.sensor_id_for_observation(generic) == "camera_ids_imaging_new_1"
