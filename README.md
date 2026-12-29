# ia-swarm

Drone mesh for the FHSS FPV link on libdevourer (RTL8812AU): up to 6 drones and
a ground station, multi-hop relay, positions and video shared between drones,
works without the ground, every packet on both 2.4 GHz and 5 GHz.

Design: [docs/MESH.md](docs/MESH.md). Code: `fpv_mesh`, phase 1 of the build
order (turn grid, every node hears every node, frame v2). Not tested on
hardware yet.

## Layout

| Path | Content |
|---|---|
| `src/` | one program per file, `src/<name>.cpp` builds `build/<name>` |
| `devourer/` | OpenIPC devourer (git submodule), built for Jaguar1 (RTL8812AU) only |
| `config/fpv/` | `/etc/fpv/<side>.conf` files (FPV_BIN, FPV_ARGS) |
| `config/systemd/` | `fpv@.service` template (`fpv@air`, `fpv@ground`) |
| `config/udev/` | user access to the RTL8812AU adapters |
| `config/modprobe/` | keeps kernel drivers off the adapters |
| `docs/` | design (`MESH.md`) |

## Build

```sh
git clone --recursive https://github.com/amtcvx/ia-swarm.git
cd ia-swarm
sudo apt-get install -y cmake build-essential pkg-config libusb-1.0-0-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

## Install (both sides)

```sh
sudo install -m 644 config/udev/99-fpv-rtl8812au.rules /etc/udev/rules.d/
sudo install -m 644 config/modprobe/no-8812au.conf /etc/modprobe.d/
sudo udevadm control --reload && sudo udevadm trigger
sudo install -m 755 build/fpv_mesh /usr/local/bin/
sudo install -m 644 config/systemd/fpv@.service /etc/systemd/system/
sudo install -d /etc/fpv
sudo install -m 644 config/fpv/air.conf /etc/fpv/      # drone; set --node 1..6
sudo install -m 644 config/fpv/ground.conf /etc/fpv/   # ground
sudo systemctl daemon-reload
sudo systemctl enable --now fpv@air                    # or fpv@ground
```

## fpv_mesh (phase 1)

Up to 7 nodes: node 0 = ground, 1..6 = drones, two adapters each (link 0 on
2.4 GHz, link 1 on 5 GHz). Every frame goes out on both bands; the receiver
keeps the first copy.

```
| guard 2.5 ms | node 0 | gap 1 ms | node 1 | gap | ... | node 6 | gap | guard |
```

Each slot (20 ms) has one turn per node (1.14 ms with 7 nodes). The master
(`--master`, default node 0) leads the clock; the others follow its sync
markers. Every node sends one beacon per slot per band, so each neighbour's
beacons per second give its delivery ratio on each band.

```sh
fpv_mesh ground -v                  # node 0, master
fpv_mesh air --node 1 -v            # drone 1
fpv_mesh air --node 2 -v            # drone 2
```

| node | in | out |
|---|---|---|
| any | TUN `fpv0` 10.5.0.(1+k) | IP to any node in direct range |
| drone | video udp :5600 | to the sink (`--sink`, default node 0) |
| drone | `/dev/ttyS4` 115200 PPRZLINK | to every node; uplink from node 0 back to the serial |
| ground | udp :4243 (Paparazzi uplink) | to every drone |
| ground | | video of node k on udp 5600+k, telemetry of every drone on udp 4242 |

`-v` prints, once a second, the node's state (MASTER / LOCK / scan) and one
line per neighbour: heard, delivery ratio and RSSI on 2.4 and 5 GHz, and
what was received from it. `--trace FILE` writes `FILE_link0.csv`,
`FILE_link1.csv` (per slot), `FILE_pkts.csv` (per packet, which band
delivered it) and `FILE_nbr.csv` (per neighbour, per second).

All nodes must agree on `--nodes --master --seed --channels0 --channels1
--slot-ms --guard-us --gap-us` (the defaults and the config files do).

Not in phase 1: relaying, stratum and master takeover (a node that does not
hear the master stays silent and scans), routing, load-based turns.
