import json
import pathlib
import subprocess
from types import SimpleNamespace

import pytest
import yaml

from vixel_network import network_setup
from vixel_network.network_setup import (
    NetworkSetupError,
    commands_for,
    foreign_subnet_conflicts,
    host_tuning_commands,
    load_networks,
    require_linuxptp,
)


def ip_addr_show(**interfaces):
    """Fake subprocess.run answering `ip -j -4 addr show` with the given CIDRs."""
    output = json.dumps([
        {
            "ifname": name,
            "addr_info": [
                {
                    "family": "inet",
                    "local": cidr.split("/")[0],
                    "prefixlen": int(cidr.split("/")[1]),
                }
                for cidr in cidrs
            ],
        }
        for name, cidrs in interfaces.items()
    ])
    return lambda _command, **_kwargs: SimpleNamespace(stdout=output)


def write_machine(path: pathlib.Path, networks):
    path.write_text(yaml.safe_dump({
        "schema_version": 1,
        "managed_networks": {
            key: {"approved": True, **value} for key, value in networks.items()
        },
    }), encoding="utf-8")


def test_builds_persistent_network_manager_profile(tmp_path):
    machine = tmp_path / "machine.yaml"
    write_machine(machine, {
        "front": {
            "interface": "enp7s0",
            "interface_mac": "02:00:00:00:00:02",
            "host_cidr": "192.168.2.1/24",
            "mtu": 9000,
            "rp_filter": 0,
        }
    })
    network = load_networks(str(machine))[0]
    commands = commands_for(network, profile_exists=False)
    flattened = [item for command in commands for item in command]
    assert "vixel-front" in flattened
    assert "192.168.2.1/24" in flattened
    assert "9000" in flattened
    assert "ipv4.never-default" in flattened
    assert "02:00:00:00:00:02" in flattened
    assert ["ethtool", "-G", "enp7s0", "rx", "4096"] in commands


def test_down_port_profile_is_prepared_without_activation(tmp_path):
    machine = tmp_path / "machine.yaml"
    write_machine(machine, {
        "spare": {
            "interface": "enp8s0",
            "interface_mac": "02:00:00:00:00:04",
            "host_cidr": "192.168.4.1/24",
        }
    })
    network = load_networks(str(machine))[0]
    commands = commands_for(network, profile_exists=False, activate=False)
    assert not any(command[:3] == ["nmcli", "connection", "up"] for command in commands)
    assert any("connection.autoconnect" in command for command in commands)


def test_host_tuning_defaults_support_full_resolution_udp_frames(tmp_path):
    machine = tmp_path / "machine.yaml"
    write_machine(machine, {
        "front": {"interface": "enp7s0", "host_cidr": "192.168.2.1/24"}
    })

    commands = host_tuning_commands(str(machine))

    assert ["sysctl", "-w", "net.core.rmem_max=33554432"] in commands
    assert ["sysctl", "-w", "net.core.netdev_max_backlog=4096"] in commands


def test_duplicate_interface_is_rejected(tmp_path):
    machine = tmp_path / "machine.yaml"
    write_machine(machine, {
        "one": {"interface": "enp7s0", "host_cidr": "192.168.2.1/24"},
        "two": {"interface": "enp7s0", "host_cidr": "192.168.3.1/24"},
    })
    with pytest.raises(NetworkSetupError, match="managed more than once"):
        load_networks(str(machine))


def test_overlapping_subnet_is_rejected(tmp_path):
    machine = tmp_path / "machine.yaml"
    write_machine(machine, {
        "one": {"interface": "enp7s0", "host_cidr": "192.168.2.1/24"},
        "two": {"interface": "enp10s0", "host_cidr": "192.168.2.2/24"},
    })
    with pytest.raises(NetworkSetupError, match="overlaps"):
        load_networks(str(machine))


def camera_network(tmp_path):
    machine = tmp_path / "machine.yaml"
    write_machine(machine, {
        "camera_link_0": {"interface": "enp7s0", "host_cidr": "10.213.0.1/24"},
    })
    return load_networks(str(machine))


def test_lte_router_on_camera_subnet_is_reported(tmp_path):
    run = ip_addr_show(
        lo=["127.0.0.1/8"],
        enp7s0=["10.213.0.1/24"],
        wlp2s0=["10.213.0.57/24"],
    )

    assert foreign_subnet_conflicts(camera_network(tmp_path), run) == [
        "camera_link_0 subnet 10.213.0.0/24 overlaps wlp2s0 address 10.213.0.57/24"
    ]


def test_camera_interface_loopback_and_other_ranges_do_not_conflict(tmp_path):
    run = ip_addr_show(
        lo=["127.0.0.1/8"],
        enp7s0=["10.213.0.1/24"],
        wlp2s0=["192.168.8.100/24"],
        # A broad VPN route whose own address is outside the camera subnet
        # loses to the camera NIC's longer prefix.
        tun0=["10.8.0.2/8"],
    )

    assert foreign_subnet_conflicts(camera_network(tmp_path), run) == []


def test_broader_network_with_address_inside_camera_subnet_conflicts(tmp_path):
    run = ip_addr_show(wlp2s0=["10.213.0.200/16"])

    assert foreign_subnet_conflicts(camera_network(tmp_path), run) == [
        "camera_link_0 subnet 10.213.0.0/24 overlaps wlp2s0 address 10.213.0.200/16"
    ]


def test_apply_continues_past_a_failed_conflict_probe(tmp_path, capsys):
    machine = tmp_path / "machine.yaml"
    write_machine(machine, {
        "camera_link_0": {"interface": "vixel-test-absent0", "host_cidr": "10.213.0.1/24"},
    })

    def run(command, **_kwargs):
        if command[:3] == ["ip", "-o", "route"]:
            return SimpleNamespace(stdout="default via 192.168.8.1 dev wlp2s0\n")
        raise subprocess.CalledProcessError(1, command)

    # The boot service must get past the conflict probe to the per-interface
    # checks; here that is the (deliberately) missing interface.
    with pytest.raises(NetworkSetupError, match="does not exist"):
        network_setup.apply_networks(str(machine), dry_run=True, run=run)
    assert "cannot check camera subnet conflicts" in capsys.readouterr().err


def test_validate_fails_when_another_interface_uses_a_camera_subnet(
    tmp_path, monkeypatch, capsys
):
    machine = tmp_path / "machine.yaml"
    write_machine(machine, {
        "camera_link_0": {"interface": "enp7s0", "host_cidr": "10.213.0.1/24"},
    })
    conflict = "camera_link_0 subnet 10.213.0.0/24 overlaps wlp2s0 address 10.213.0.57/24"
    monkeypatch.setattr(
        network_setup, "foreign_subnet_conflicts", lambda _networks: [conflict]
    )

    assert network_setup.main(["--machine-file", str(machine), "validate"]) == 1
    error = capsys.readouterr().err
    assert "also used by another interface" in error
    assert conflict in error


@pytest.mark.parametrize("approved", ["false", 0, 1, None])
def test_approval_must_be_an_explicit_boolean(tmp_path, approved):
    machine = tmp_path / "machine.yaml"
    value = {
        "interface": "enp7s0",
        "host_cidr": "192.168.2.1/24",
    }
    if approved is not None:
        value["approved"] = approved
    machine.write_text(yaml.safe_dump({
        "schema_version": 1,
        "managed_networks": {"front": value},
    }), encoding="utf-8")

    with pytest.raises(NetworkSetupError, match="approved must be an explicit boolean"):
        load_networks(str(machine))


def test_missing_linuxptp_has_install_command():
    with pytest.raises(NetworkSetupError, match="sudo apt install linuxptp"):
        require_linuxptp(lambda _command: None)


def test_linuxptp_check_accepts_both_commands():
    require_linuxptp(lambda command: f"/usr/sbin/{command}")
