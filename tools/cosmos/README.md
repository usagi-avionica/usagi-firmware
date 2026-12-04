# COSMOS ground station

[OpenC3 COSMOS](https://openc3.com) setup for reading Usagi telemetry. This
folder holds the COSMOS project files (from
[cosmos-project](https://github.com/OpenC3/cosmos-project), release pinned
by `OPENC3_TAG` in `.env`) and the `openc3-cosmos-usagi` plugin with the
packet definitions. COSMOS itself runs from the released Docker images.

## Layout

| Path | What |
|------|------|
| `openc3-cosmos-usagi/` | The plugin: target, telemetry definitions, screens, interface |
| `serial-bridge.sh` | Serves the board's USB serial port on TCP for COSMOS |
| `compose.override.yaml` | Our compose changes (demo disabled) |
| `update-cosmos.sh` | Moves the COSMOS project files to another release |
| everything else | Upstream cosmos-project files, don't edit (see `.env` header) |

## Data path

```
board ──USB CDC──> serial-bridge.sh (host, TCP 8081) ──> COSMOS USAGI_INT (Docker)
```

The core board relays CAN packets on USB as COBS-framed postcard
`protocol::packet::Packet`s: every message, and every response or error
addressed to the ground station. COSMOS removes the framing with its built-in
`COBS` protocol and identifies packets by their first two bytes (packet kind
and `Message` or `Service` index). Commands go the other way as requests from
`Node::Ground`. See the headers of `openc3-cosmos-usagi/targets/USAGI/cmd_tlm/`
`tlm.txt` and `cmd.txt` for the byte layout.

## First run

Requires Docker (or Podman) with compose, and `socat` for the bridge.

```sh
cd tools/cosmos
./openc3.sh run                     # first start pulls the images, takes a few minutes
```

Open http://localhost:2900 and set the admin password. Then build and install
the plugin:

```sh
cd openc3-cosmos-usagi
../openc3.sh cli rake build VERSION=0.1.0
../openc3.sh cli load openc3-cosmos-usagi-0.1.0.gem
```

Plug in the board and start the bridge, leaving it running:

```sh
./serial-bridge.sh                  # or ./serial-bridge.sh /dev/ttyACM0
```

`USAGI_INT` in CmdTlmServer should turn connected. Telemetry shows up in
Packet Viewer, Telemetry Grapher, and the `USAGI OVERVIEW` screen in
Telemetry Viewer.

## Changing telemetry

When the `Message` enum or the `services!` list in
`crates/protocol/src/packet.rs` changes, update `tlm.txt` and `cmd.txt` to
match, and the `usb_layout` test in that file. The `MSG_ID` of each packet is
the variant's position in the enum, so inserting a variant shifts every packet
after it. Then rebuild
and load with a higher version; `cli load` upgrades the installed plugin:

```sh
../openc3.sh cli rake build VERSION=0.1.1
../openc3.sh cli load openc3-cosmos-usagi-0.1.1.gem
```

You can also upload the `.gem` from the Admin Console > Plugins page.

## Notes

- **Secrets**: `.env` ships the upstream default passwords. That's fine on a
  workstation since COSMOS only listens on localhost. Before exposing it on a
  network, put new values in `.env.local` (gitignored) as described in the
  header of `.env`.
- **Bridge address**: COSMOS reaches the host as `host.docker.internal`. On
  Linux the bridge listens on the `docker0` address (often `172.17.0.1`),
  otherwise on `127.0.0.1` (Docker Desktop). Override with `BIND=` and `PORT=`.
  If you change the port, also change `bridge_port` when installing the plugin.
  A host firewall must allow traffic from the Docker networks to that port.
- **Windows / no socat**: COSMOS 7 also has its own host bridge
  (`openc3-cosmos-app`) that can open serial ports directly.
- **Upgrading COSMOS**: run `./update-cosmos.sh vX.Y.Z`, not
  `openc3.sh upgrade`: the latter expects to run in its own cosmos-project
  repository.
- **Web UI edits**: screens or procedures edited in COSMOS are saved under
  `plugins/DEFAULT/targets_modified/` (kept visible to git). Copy them into the
  plugin to keep them.
- **Licenses**: the project files are under the OpenC3 Builder's License
  (`LICENSE.md`), COSMOS itself is AGPLv3 (`LICENSE.txt`).
