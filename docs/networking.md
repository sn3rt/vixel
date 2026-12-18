# Networking and camera provisioning

Vixel manages only interfaces listed under `managed_networks` in
`/etc/vixel/machine.yaml`. Each entry binds a Linux interface name to its
hardware MAC address, preventing an interface rename from applying sensor
network settings to the wrong NIC.

## Safety model

- The default route interface, loopback, and MAC mismatches are rejected.
- A network must be explicitly marked `approved` before enrollment or ForceIP.
- Every managed interface has its own subnet and address pool.
- Vixel uses volatile GVCP ForceIP assignments and does not overwrite camera
  persistent IP, DHCP, or link-local settings.
- Root privileges are needed for host network and PTP clock services, not
  normal ROS nodes.

`approved` is required for every configured entry and must be the YAML boolean
`true` or `false`; quoted strings such as `"false"` are rejected. Start a new
or changed link with `approved: false`. Cameras on that configured link remain
visible for inventory and diagnostics, but Vixel does not treat them as
managed, assign addresses, enroll them, or open capture sessions. Set
`auto_enroll: true` only as a separate, deliberate choice after approving the
link.

Always inspect the commands first:

```bash
ros2 run vixel_network vixel-network-setup -- \
  --machine-file /etc/vixel/machine.yaml apply --dry-run
```

For a new or changed link, use this order:

1. Keep `approved: false`, set the expected interface MAC and subnet, and run
   both `vixel -- config validate` and the network setup dry run.
2. Confirm the interface, MAC, subnet, address pool, mode, and printed host
   commands against the physical port.
3. Change `approved` to `true`; enable `auto_enroll` only if unattended
   enrollment is intended.
4. Validate again, apply the host network configuration, and restart the Vixel
   stack. Static configuration is not hot-reloaded consistently across nodes.

Apply them using the installed executable's absolute path so `sudo` does not
depend on a development shell's `PATH`:

```bash
sudo env "PYTHONPATH=$PYTHONPATH" \
  "$(ros2 pkg prefix vixel_network)/lib/vixel_network/vixel-network-setup" \
  --machine-file /etc/vixel/machine.yaml apply
```

The setup creates persistent, no-gateway NetworkManager profiles, configures
MTU and reverse-path filtering, increases UDP receive/backlog limits, and
adjusts NIC RX rings when supported. Disconnected ports remain configured and
activate when link carrier appears.

Camera `packet_delay` is equally important when several NICs share one PCIe
uplink. The 50,000 ns default paces image transfer while leaving PTP exposure
timing unchanged. Validate a machine under simultaneous capture with
`ethtool -S <interface>`; increasing `rx_missed_errors` or `rx_fifo_errors`
means aggregate camera traffic still exceeds the host path.

Every approved camera NIC with exactly one hardware clock participates in the
PC-mastered PTP domain. When it starts, `vixel-ptp-supervisor` discovers those
clocks, runs one `ptp4l` grandmaster port per link using E2E delay measurement,
and disciplines secondary NIC clocks to a deterministic primary with `phc2sys`.
Links that are unapproved, absent (for example an unplugged USB adapter), or
without a usable hardware clock are skipped with a warning in
`journalctl -u vixel-ptp`, so they never take PTP away from the other cameras.
Restart `vixel-ptp.service` after plugging in a link that was absent at start.
Likewise, `vixel-network-setup apply` warns about and skips an absent interface.
Its NetworkManager profile from an earlier apply activates when it reappears.
Follower offsets above 1 ms are stepped immediately: some NIC hardware clocks
jump by several seconds when a direct camera link is unplugged, and slewing such
an offset would otherwise keep that camera out of PTP lock for minutes.
Its generated configuration is installed at `/etc/linuxptp/vixel-ptp4l.conf`
so it works with the default Ubuntu `ptp4l` AppArmor profile.

## Direct and switched ports

`direct` mode reserves a port for one enrolled camera. A different camera on an
occupied port is reported as a replacement and needs operator confirmation.

`switched` mode permits multiple cameras behind one interface and allocates
addresses from the configured pool up to `switched_max_devices`. Use separate,
non-overlapping subnets for every managed interface.

## Choosing camera subnets

Camera subnets must also stay clear of every *other* network the computer may
join. A field internet link, such as an LTE/SIM Wi-Fi hotspot or a USB modem, or
a site or office network, hands out addresses by DHCP. If those land inside a
camera subnet, the kernel has two routes for the same range, and camera traffic
and GVCP discovery can leave through the wrong interface.

Use `10.213.N.0/24`, one /24 per camera port, with the host on `.1` and the camera
pool in `.11`–`.42`:

| Port | `host_cidr` | `address_pool` |
|---|---|---|
| `camera_link_0` | `10.213.0.1/24` | `10.213.0.11`–`10.213.0.42` |
| `camera_link_1` | `10.213.1.1/24` | `10.213.1.11`–`10.213.1.42` |

Avoid ranges that routers and common software use by default:

| Range | Commonly used by |
|---|---|
| `192.168.0.x`–`192.168.11.x`, `192.168.100.x`, `192.168.178.x` | Home, office, and LTE routers (for example `192.168.8.x` on Huawei and GL.iNet, `192.168.11.x` on Buffalo) |
| `10.0.x.x`, `10.1.x.x`, `10.10.x.x` | Routers and site networks |
| `10.42.x.x` | NetworkManager hotspot sharing, k3s |
| `10.8.x.x` | OpenVPN |
| `10.96.x.x`, `10.244.x.x` | Kubernetes |
| `172.17.x.x`–`172.31.x.x` | Docker networks |
| `100.64.0.0/10` | Mobile-carrier NAT, Tailscale/NetBird-style overlays |
| `169.254.0.0/16` | Link-local fallback |

Only an address *inside* a camera subnet conflicts. A broader network whose
own address lies outside the subnet, such as a VPN on `10.8.0.2/8`, is
harmless: the camera interface's /24 is more specific and still wins.

Vixel checks this on the running host:

- `vixel-network-setup validate` fails when any other interface holds an
  address inside a managed camera subnet.
- `vixel-network-setup apply` prints the same finding as a `warning:` and
  continues, so the boot service never leaves camera links unconfigured.
- The dashboard port card switches to `address_conflict` and names the other
  interface while the clash lasts, for example after a hotspot connects.

If a hotspot clashes in the field and you cannot re-address the cameras yet,
change the hotspot's LAN range in its admin page instead.

## Re-addressing an existing machine

Each enrolled camera's address is stored as `assigned_address` in the runtime
inventory. The registry rejects addresses outside their port's `host_cidr`, so
change both files together:

1. Stop the Vixel stack.
2. Edit the static configuration and set the new `host_cidr` and `address_pool`
   for every port:

   ```bash
   ros2 run vixel_manager vixel -- config edit
   ```

3. Find the inventory with `ros2 run vixel_manager vixel -- config paths`,
   back it up, and move each port's addresses to the new prefix. The last
   octet stays the same, so cameras keep their pool position. Run once per
   port, adjusting both prefixes. Run the commands as the operator who owns
   the inventory, not with `sudo`: `sed -i` as root would leave a root-owned
   file that the stack can no longer update.

   ```bash
   inventory=/var/lib/vixel/inventory.yaml
   cp -p "$inventory" "$inventory.before-readdress"
   sed -i 's/^\( *assigned_address: \)192\.168\.10\./\110.213.0./' "$inventory"
   ```

4. Validate both files and the host, then apply:

   ```bash
   ros2 run vixel_manager vixel -- config validate
   ros2 run vixel_network vixel-network-setup -- \
     --machine-file /etc/vixel/machine.yaml validate
   ros2 run vixel_network vixel-network-setup -- \
     --machine-file /etc/vixel/machine.yaml apply --dry-run
   sudo env "PYTHONPATH=$PYTHONPATH" \
     "$(ros2 pkg prefix vixel_network)/lib/vixel_network/vixel-network-setup" \
     --machine-file /etc/vixel/machine.yaml apply
   ```

5. Start the stack. The GenICam provider sees that each camera's current
   address differs from its assignment and moves it with a volatile GVCP
   ForceIP (`Restoring <sensor> by GVCP ForceIP` in the log). Camera persistent
   IP settings are not changed.

## Boot setup

After validating the configuration, provision both boot services once:

```bash
sudo env "PYTHONPATH=$PYTHONPATH" \
  "$(ros2 pkg prefix vixel_network)/lib/vixel_network/vixel-network-setup" \
  --machine-file /etc/vixel/machine.yaml install-service
```

The command creates, enables, and immediately starts
`vixel-network-setup.service` and `vixel-ptp.service`. Systemd starts them on
every later boot, so no manual PTP start is required.

Re-run validation, `apply`, and the Vixel stack restart after tuning or
interface changes. The example configuration is documentation only; never
apply it without replacing its synthetic values.
