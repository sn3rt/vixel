import pytest

from vixel_network.network_setup import (
    ManagedNetwork,
    NetworkSetupError,
    render_ptp4l_config,
)
from vixel_network.ptp_supervisor import (
    PtpPort,
    discover_ptp_ports,
    phc2sys_command,
    ptp4l_command,
)


def network(network_id, interface, approved=True):
    return ManagedNetwork(
        network_id, interface, "", "10.213.0.1/24", 9000, 0, 4096, approved=approved
    )


def add_interface(root, interface, *clocks):
    """Create a fake /sys/class/net/<interface> with the given PTP clocks."""
    directory = root / interface / "device" / "ptp"
    directory.mkdir(parents=True)
    for clock in clocks:
        (directory / clock).touch()


def test_discovers_and_sorts_dynamic_hardware_clocks(tmp_path):
    for interface, clock in (("enp10s0", "ptp5"), ("enp7s0", "ptp1")):
        add_interface(tmp_path, interface, clock)
    ports = discover_ptp_ports(
        [network("rear", "enp10s0"), network("front", "enp7s0")], tmp_path
    )
    assert ports == [
        PtpPort("front", "enp7s0", "/dev/ptp1"),
        PtpPort("rear", "enp10s0", "/dev/ptp5"),
    ]


def test_unusable_links_are_skipped_and_the_rest_keep_ptp(tmp_path):
    add_interface(tmp_path, "enp7s0", "ptp1")       # usable
    add_interface(tmp_path, "enx001122")            # USB NIC without a hardware clock
    add_interface(tmp_path, "enp9s0", "ptp2", "ptp3")  # ambiguous clocks
    add_interface(tmp_path, "enp11s0", "ptp4")      # has a clock but is not approved
    warnings = []

    ports = discover_ptp_ports(
        [
            network("front", "enp7s0"),
            network("usb", "enx001122"),
            network("dual", "enp9s0"),
            network("unplugged", "enp10s0"),  # absent from sysfs
            network("new", "enp11s0", approved=False),
        ],
        tmp_path,
        warn=warnings.append,
    )

    assert ports == [PtpPort("front", "enp7s0", "/dev/ptp1")]
    assert len(warnings) == 4
    assert any("enp10s0 does not exist" in warning for warning in warnings)
    assert any("unapproved" in warning and "enp11s0" in warning for warning in warnings)


def test_no_usable_hardware_clock_is_actionable(tmp_path):
    add_interface(tmp_path, "enp7s0")
    with pytest.raises(NetworkSetupError, match="single hardware PTP clock"):
        discover_ptp_ports([network("front", "enp7s0")], tmp_path, warn=lambda _: None)


def test_linuxptp_commands_use_e2e_and_primary_phc():
    primary = PtpPort("a", "enp7s0", "/dev/ptp1")
    follower = PtpPort("b", "enp8s0", "/dev/ptp2")
    assert ptp4l_command(primary, "/etc/linuxptp/vixel-ptp4l.conf")[-2:] == [
        "enp7s0", "-m"
    ]
    assert phc2sys_command(primary, follower) == [
        "phc2sys", "-s", "/dev/ptp1", "-c", "/dev/ptp2",
        "-O", "0", "-R", "16", "-S", "0.001", "-m",
    ]
    config = render_ptp4l_config()
    assert "delay_mechanism E2E" in config
    assert "serverOnly 1" in config


def test_supervisor_requires_a_readable_installed_config(tmp_path):
    from vixel_network.ptp_supervisor import PtpSupervisor

    supervisor = PtpSupervisor(
        [PtpPort("front", "enp7s0", "/dev/ptp1")],
        config_path=tmp_path / "missing.conf",
    )
    with pytest.raises(NetworkSetupError, match="re-run vixel-network-setup"):
        supervisor.start()
