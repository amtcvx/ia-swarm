# ia-swarm

Drone mesh for the FHSS FPV link on libdevourer (RTL8812AU): up to 6 drones and
a ground station, multi-hop relay, positions and video shared between drones,
works without the ground, every packet on both 2.4 GHz and 5 GHz.

Status: design only, see [docs/MESH.md](docs/MESH.md). No program yet.

Builds on the programs in [amtcvx/ia-rep](https://github.com/amtcvx/ia-rep)
(`fpv_ssh_telem_swarm` and friends), with the same layout.

## Layout

| Path | Content |
|---|---|
| `src/` | one program per file, `src/<name>.cpp` builds `build/<name>` |
| `devourer/` | OpenIPC devourer (git submodule, pinned to the same commit as ia-rep), built for Jaguar1 (RTL8812AU) only |
| `config/fpv/` | `/etc/fpv/<side>.conf` files (FPV_BIN, FPV_ARGS) |
| `config/systemd/` | `fpv@.service` template (`fpv@air`, `fpv@ground`) |
| `config/udev/` | user access to the RTL8812AU adapters |
| `config/modprobe/` | keeps kernel drivers off the adapters |
| `docs/` | design (`MESH.md`) |
| `tools/` | trace analysis and helpers |
| `notes/` | install notes |

## Build

```sh
git clone --recursive git@github.com:amtcvx/ia-swarm.git
cd ia-swarm
sudo apt-get install -y cmake build-essential pkg-config libusb-1.0-0-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
```

## Install (both sides)

```sh
sudo install -m 644 config/udev/99-fpv-rtl8812au.rules /etc/udev/rules.d/
sudo install -m 644 config/modprobe/no-8812au.conf /etc/modprobe.d/
sudo udevadm control --reload && sudo udevadm trigger
sudo install -m 644 config/systemd/fpv@.service /etc/systemd/system/
sudo systemctl daemon-reload
```
