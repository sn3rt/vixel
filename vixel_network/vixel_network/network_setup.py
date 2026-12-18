from __future__ import annotations

import argparse
import ipaddress
import json
import os
import pathlib
import shlex
import shutil
import subprocess
import sys
from dataclasses import dataclass
from typing import Callable

import yaml


class NetworkSetupError(RuntimeError):
    pass


def render_ptp4l_config() -> str:
    return "\n".join([
        "[global]",
        "time_stamping hardware",
        "network_transport UDPv4",
        "delay_mechanism E2E",
        "serverOnly 1",
        "gmCapable 1",
        "priority1 10",
        "priority2 10",
        "logging_level 6",
        "",
    ])


def require_linuxptp(which: Callable = shutil.which) -> None:
    missing = [command for command in ("ptp4l", "phc2sys") if not which(command)]
    if missing:
        raise NetworkSetupError(
            "linuxptp is required for synchronized camera groups; "
            "install it with: sudo apt install linuxptp "
            f"(missing: {', '.join(missing)})"
        )


@dataclass(frozen=True)
class ManagedNetwork:
    network_id: str
    interface: str
    interface_mac: str
    host_cidr: str
    mtu: int
    rp_filter: int
    rx_ring_size: int
    approved: bool = True

    @property
    def profile(self) -> str:
        return f"vixel-{self.network_id}"


def _load_machine(path: str) -> dict:
    try:
        with open(path, "r", encoding="utf-8") as stream:
            root = yaml.safe_load(stream) or {}
    except (OSError, yaml.YAMLError) as error:
        raise NetworkSetupError(f"cannot read {path}: {error}") from error
    if root.get("schema_version", 1) != 1:
        raise NetworkSetupError("unsupported machine schema_version")
    return root


def load_networks(path: str) -> list[ManagedNetwork]:
    root = _load_machine(path)
    raw_networks = root.get("managed_networks") or {}
    if not isinstance(raw_networks, dict) or not raw_networks:
        raise NetworkSetupError("machine YAML defines no managed_networks")
    networks = []
    seen_interfaces: set[str] = set()
    seen_subnets: list[ipaddress.IPv4Network] = []
    for network_id, value in raw_networks.items():
        try:
            if "approved" not in value or type(value["approved"]) is not bool:
                raise NetworkSetupError(
                    f"managed network {network_id} approved must be an explicit boolean"
                )
            if "auto_enroll" in value and type(value["auto_enroll"]) is not bool:
                raise NetworkSetupError(
                    f"managed network {network_id} auto_enroll must be a boolean"
                )
            interface = str(value["interface"])
            interface_mac = str(value.get("interface_mac", "")).lower()
            host = ipaddress.ip_interface(str(value["host_cidr"]))
            mtu = int(value.get("mtu", 9000))
            rp_filter = int(value.get("rp_filter", 0))
            rx_ring_size = int(value.get("rx_ring_size", 4096))
        except NetworkSetupError:
            raise
        except (KeyError, TypeError, ValueError) as error:
            raise NetworkSetupError(f"invalid managed network {network_id}") from error
        if not isinstance(host, ipaddress.IPv4Interface):
            raise NetworkSetupError(f"managed network {network_id} must use IPv4")
        if interface in seen_interfaces:
            raise NetworkSetupError(f"interface {interface} is managed more than once")
        if any(host.network.overlaps(previous) for previous in seen_subnets):
            raise NetworkSetupError(f"subnet {host.network} overlaps another managed network")
        if mtu < 1500 or rp_filter not in (0, 1, 2) or rx_ring_size < 256:
            raise NetworkSetupError(
                f"managed network {network_id} has invalid MTU, rp_filter, or RX ring size"
            )
        seen_interfaces.add(interface)
        seen_subnets.append(host.network)
        networks.append(ManagedNetwork(
            network_id, interface, interface_mac, str(host), mtu, rp_filter, rx_ring_size,
            approved=value["approved"],
        ))
    return networks


def host_tuning_commands(path: str) -> list[list[str]]:
    tuning = _load_machine(path).get("host_tuning") or {}
    try:
        receive_buffer = int(tuning.get("udp_receive_buffer_bytes", 33554432))
        netdev_backlog = int(tuning.get("netdev_max_backlog", 4096))
    except (TypeError, ValueError) as error:
        raise NetworkSetupError("invalid host_tuning values") from error
    if receive_buffer < 1048576:
        raise NetworkSetupError("udp_receive_buffer_bytes must be at least 1048576")
    if netdev_backlog < 1000:
        raise NetworkSetupError("netdev_max_backlog must be at least 1000")
    return [
        ["sysctl", "-w", f"net.core.rmem_max={receive_buffer}"],
        ["sysctl", "-w", f"net.core.netdev_max_backlog={netdev_backlog}"],
    ]


def default_route_interfaces(run: Callable = subprocess.run) -> set[str]:
    result = run(
        ["ip", "-o", "route", "show", "default"],
        check=True,
        text=True,
        capture_output=True,
    )
    interfaces = set()
    words = result.stdout.split()
    for index, word in enumerate(words[:-1]):
        if word == "dev":
            interfaces.add(words[index + 1])
    return interfaces


def foreign_subnet_conflicts(networks: list[ManagedNetwork],
                             run: Callable = subprocess.run) -> list[str]:
    """Describe addresses on other interfaces that fall inside a camera subnet.

    This catches, for example, an LTE or Wi-Fi router handing out the same
    range as a camera port, which lets camera traffic leave through the wrong
    NIC. A broader network whose own address lies outside the camera subnet
    (a VPN 10.0.0.0/8, for example) is harmless: the camera NIC's longer
    prefix still wins, so it is not reported.
    """
    result = run(
        ["ip", "-j", "-4", "addr", "show"],
        check=True,
        text=True,
        capture_output=True,
    )
    try:
        interfaces = json.loads(result.stdout or "[]")
    except ValueError as error:
        raise NetworkSetupError(f"cannot parse host addresses: {error}") from error
    conflicts = []
    for network in networks:
        subnet = ipaddress.ip_interface(network.host_cidr).network
        for interface in interfaces:
            name = str(interface.get("ifname", ""))
            if name in ("lo", network.interface):
                continue
            for entry in interface.get("addr_info", []):
                if entry.get("family") != "inet":
                    continue
                address = ipaddress.ip_interface(f"{entry['local']}/{entry['prefixlen']}")
                if address.ip in subnet:
                    conflicts.append(
                        f"{network.network_id} subnet {subnet} overlaps {name} address {address}"
                    )
    return conflicts


def commands_for(network: ManagedNetwork, profile_exists: bool,
                 activate: bool = True) -> list[list[str]]:
    commands: list[list[str]] = []
    if not profile_exists:
        commands.append([
            "nmcli", "connection", "add", "type", "ethernet",
            "ifname", network.interface, "con-name", network.profile,
        ])
    commands.append([
        "nmcli", "connection", "modify", network.profile,
        "connection.interface-name", network.interface,
        "connection.autoconnect", "yes",
        "connection.autoconnect-priority", "100",
        "ipv4.method", "manual",
        "ipv4.addresses", network.host_cidr,
        "ipv4.gateway", "",
        "ipv4.never-default", "yes",
        "ipv4.ignore-auto-dns", "yes",
        "ipv6.method", "disabled",
        "802-3-ethernet.mtu", str(network.mtu),
    ])
    if network.interface_mac:
        commands[-1].extend(["802-3-ethernet.mac-address", network.interface_mac])
    if activate:
        commands.append(["nmcli", "connection", "up", network.profile])
    commands.append(["ethtool", "-G", network.interface, "rx", str(network.rx_ring_size)])
    commands.append([
        "sysctl", "-w", f"net.ipv4.conf.{network.interface}.rp_filter={network.rp_filter}"
    ])
    return commands


def profile_names(run: Callable = subprocess.run) -> set[str]:
    result = run(
        ["nmcli", "-t", "-f", "NAME", "connection", "show"],
        check=True,
        text=True,
        capture_output=True,
    )
    return {line for line in result.stdout.splitlines() if line}


def apply_networks(machine_file: str, dry_run: bool = False,
                   run: Callable = subprocess.run) -> None:
    networks = load_networks(machine_file)
    defaults = default_route_interfaces(run)
    # Warn instead of failing: this also runs as a boot service, and refusing
    # here would leave every camera link unconfigured.
    try:
        conflicts = foreign_subnet_conflicts(networks, run)
    except (NetworkSetupError, subprocess.CalledProcessError, OSError) as error:
        print(f"warning: cannot check camera subnet conflicts: {error}", file=sys.stderr)
        conflicts = []
    for conflict in conflicts:
        print(
            f"warning: {conflict}; camera traffic may use the wrong interface",
            file=sys.stderr,
        )
    existing = profile_names(run) if not dry_run else set()
    for command in host_tuning_commands(machine_file):
        if dry_run:
            print(shlex.join(command))
        else:
            run(command, check=True)
    for network in networks:
        sysfs = pathlib.Path("/sys/class/net") / network.interface
        if not sysfs.exists():
            # A USB adapter or switch port may simply be unplugged at boot. Its
            # profile from an earlier apply still activates when it appears, so
            # keep configuring the other links instead of failing them all.
            print(
                f"warning: managed interface {network.interface} ({network.network_id}) "
                "does not exist; skipping it",
                file=sys.stderr,
            )
            continue
        if network.interface == "lo" or network.interface in defaults:
            raise NetworkSetupError(
                f"refusing to configure default-route interface {network.interface}"
            )
        actual_mac = (sysfs / "address").read_text(encoding="ascii").strip().lower()
        if network.interface_mac and actual_mac != network.interface_mac:
            raise NetworkSetupError(
                f"managed interface {network.interface} has MAC {actual_mac}, "
                f"expected {network.interface_mac}"
            )
        carrier_path = sysfs / "carrier"
        try:
            carrier = carrier_path.read_text(encoding="ascii").strip() == "1"
        except OSError:
            carrier = False
        for command in commands_for(
            network, network.profile in existing, activate=carrier
        ):
            if dry_run:
                print(shlex.join(command))
            else:
                run(command, check=True)


def service_environment(executable_path: pathlib.Path, environ=os.environ) -> str:
    """Return the bash `source` commands that recreate the Vixel environment at boot.

    colcon's workspace setup.bash also sources the ROS installation the
    workspace was built against, so the units follow whatever distro was used
    to build Vixel instead of assuming one.
    """
    prefix = executable_path.parents[2]
    # Isolated install (install/<package>/...) first, then a merged install.
    for workspace_setup in (prefix.parent / "setup.bash", prefix / "setup.bash"):
        if workspace_setup.exists():
            return f"source {shlex.quote(str(workspace_setup))}"
    package_setup = prefix / "share/vixel_network/local_setup.bash"
    if not package_setup.exists():
        raise NetworkSetupError("cannot locate the Vixel workspace/package setup script")
    # A package-only setup script does not chain to ROS: source it explicitly.
    distro = str(environ.get("ROS_DISTRO", ""))
    underlay = pathlib.Path("/opt/ros") / distro / "setup.bash"
    if not distro or not underlay.exists():
        raise NetworkSetupError(
            "cannot locate the ROS installation for the boot services; run "
            'install-service through sudo env "ROS_DISTRO=$ROS_DISTRO" ...'
        )
    return f"source {shlex.quote(str(underlay))} && source {shlex.quote(str(package_setup))}"


def _bash_exec_start(environment: str, executable: pathlib.Path, arguments: list[str]) -> str:
    command = f"{environment} && exec {shlex.join([str(executable), *arguments])}"
    return f"ExecStart=/bin/bash -lc {shlex.quote(command)}"


def render_network_unit(environment: str, executable: pathlib.Path, machine_file: str) -> str:
    return "\n".join([
        "[Unit]",
        "Description=Configure Vixel managed sensor networks",
        "After=NetworkManager.service",
        "Wants=NetworkManager.service",
        "",
        "[Service]",
        "Type=oneshot",
        _bash_exec_start(environment, executable, ["--machine-file", machine_file, "apply"]),
        "RemainAfterExit=yes",
        "",
        "[Install]",
        "WantedBy=multi-user.target",
        "",
    ])


def render_ptp_unit(environment: str, executable: pathlib.Path, machine_file: str) -> str:
    return "\n".join([
        "[Unit]",
        "Description=Vixel camera Precision Time Protocol grandmaster",
        # Order after network setup, but do not depend on its success: that
        # unit can fail on one link while PTP is still needed on the others.
        "After=vixel-network-setup.service",
        "Wants=vixel-network-setup.service",
        "StartLimitIntervalSec=60",
        "StartLimitBurst=5",
        "",
        "[Service]",
        "Type=simple",
        _bash_exec_start(environment, executable, ["--machine-file", machine_file]),
        "Restart=on-failure",
        "RestartSec=5",
        "",
        "[Install]",
        "WantedBy=multi-user.target",
        "",
    ])


def install_service(machine_file: str, executable: str) -> None:
    require_linuxptp()
    if os.geteuid() != 0:
        raise NetworkSetupError("install-service must run as root")
    executable_path = pathlib.Path(executable).resolve()
    environment = service_environment(executable_path)
    machine_path = str(pathlib.Path(machine_file).resolve())
    unit_path = pathlib.Path("/etc/systemd/system/vixel-network-setup.service")
    unit_path.write_text(
        render_network_unit(environment, executable_path, machine_path), encoding="utf-8"
    )
    ptp_executable = executable_path.with_name("vixel-ptp-supervisor")
    if not ptp_executable.exists():
        discovered = shutil.which("vixel-ptp-supervisor")
        if not discovered:
            raise NetworkSetupError("cannot locate vixel-ptp-supervisor")
        ptp_executable = pathlib.Path(discovered).resolve()
    linuxptp_directory = pathlib.Path("/etc/linuxptp")
    linuxptp_directory.mkdir(parents=True, exist_ok=True)
    ptp_config_path = linuxptp_directory / "vixel-ptp4l.conf"
    ptp_config_path.write_text(render_ptp4l_config(), encoding="ascii")
    ptp_config_path.chmod(0o644)
    ptp_unit_path = pathlib.Path("/etc/systemd/system/vixel-ptp.service")
    ptp_unit_path.write_text(
        render_ptp_unit(environment, ptp_executable, machine_path), encoding="utf-8"
    )
    subprocess.run(["systemctl", "daemon-reload"], check=True)
    subprocess.run(["systemctl", "enable", "vixel-network-setup.service"], check=True)
    subprocess.run(["systemctl", "enable", "vixel-ptp.service"], check=True)
    # An earlier unit may still be active while install-service replaces it.
    # Restart explicitly so the new unit and AppArmor-readable config take effect now.
    subprocess.run(["systemctl", "restart", "vixel-ptp.service"], check=True)
    print(
        f"Installed {unit_path}, {ptp_unit_path}, and {ptp_config_path}; "
        "both are enabled and the PTP service is running"
    )


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="vixel-network-setup")
    parser.add_argument("--machine-file", default="/etc/vixel/machine.yaml")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("validate")
    apply = commands.add_parser("apply")
    apply.add_argument("--dry-run", action="store_true")
    commands.add_parser("install-service")
    args = parser.parse_args(argv)
    try:
        if args.command == "validate":
            networks = load_networks(args.machine_file)
            conflicts = foreign_subnet_conflicts(networks)
            if conflicts:
                raise NetworkSetupError(
                    "camera subnet is also used by another interface: "
                    + "; ".join(conflicts)
                    + " (choose an unused host_cidr; see docs/networking.md)"
                )
            require_linuxptp()
            print(
                f"Valid configuration for {len(networks)} managed network(s); "
                "linuxptp is installed"
            )
        elif args.command == "apply":
            if not args.dry_run and os.geteuid() != 0:
                raise NetworkSetupError("apply must run as root (or use --dry-run)")
            apply_networks(args.machine_file, dry_run=args.dry_run)
        else:
            executable = shutil.which("vixel-network-setup") or sys.argv[0]
            install_service(args.machine_file, executable)
        return 0
    except (NetworkSetupError, subprocess.CalledProcessError) as error:
        print(f"vixel-network-setup: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
