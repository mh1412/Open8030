# Open8030

Open-source radio firmware for **AR8030-based video transmitters (VTX) and
receivers (VRX)**, built on Zephyr. Both transmitter (AP) and receiver (DEV)
roles have been validated on hardware, including live video transmission.

Hardware testing includes Ascent air units and the Ascent VRX, plus BETAFPV P1
Air and P1 goggles through fpvOS integration. Each device needs its matching
board profile, host configuration and loading procedure; a working profile does
not make images interchangeable. P1 Air also requires the transport integration
noted below.

[Receive-only spectator mode](docs/spectator.md) has been tested with an Ascent
VRX watching a P1 Air stream alongside P1 goggles acting as the normal receiver,
including late joining and following channel and bandwidth changes. This needs
compatible host software; Open8030 handles the radio, while camera, codec and
display handling remain on the host.

Validation is specific to the tested firmware and integration, not every board
profile or release. See [status and remaining work](docs/status.md) for release
coverage and limitations.

## Run the prebuilt firmware

The [v0.2.0 experimental release](https://github.com/mh1412/Open8030/releases/tag/v0.2.0)
includes separate Ascent VRX (`open8030.img`) and experimental Ascent Lite
VTX/AP (`open8030-vtx.img`) images. The commands below are for the **VRX only**.
The VTX asset requires a board-specific RAM-loading procedure; the VRX helper
does not support it. See the release notes for compatibility and validation limits.

On Linux with Python 3.12+, Git, curl and OpenSSH installed:

```sh
git clone --branch v0.2.0 https://github.com/mh1412/Open8030.git
cd Open8030
mkdir -p .local
curl -fL https://github.com/mh1412/Open8030/releases/download/v0.2.0/open8030.img \
  -o .local/open8030.img
./open8030 run YOUR_VRX_IP
```

Start from working stock video and replace `YOUR_VRX_IP` with the receiver address.
`run` checks the downloaded image's SHA-256 against the tagged baseline before
uploading it. No build toolchain or private profile source is needed to run this
prebuilt image. Operation is RAM-only; `./open8030 stop YOUR_VRX_IP` or a receiver
reboot returns to stock. Check fresh camera video after loading.

## Source build setup

Use Linux x86_64 with Python 3.12+ and CMake 3.20+. On Debian/Ubuntu with suitable
package versions:

```sh
sudo apt-get install build-essential cmake git python3 python3-venv \
  device-tree-compiler zlib1g-dev xz-utils file wget openssh-client
```

Board profiles are included in [profiles/](profiles/README.md), including the
matched regular Ascent VRX (`ascent-vrx.c`) configuration and gehee’s Lite VTX
(`ascent-lite.c`), Lite Plus, VRX Pro and SteadyView profiles. A BETAFPV P1 Air
profile (`betafpv-p1-air.c`) is also included from the fpvOS P1 build. This
standalone checkout does not yet include fpvOS’s additional P1 transport patch;
the profile alone does not reproduce that working integration.
The legacy build default `board-profile.c` is labelled
VRX Pro, not the regular VRX. See the [profile guide](profiles/README.md) for
current-source build commands, role selection and compatibility differences.
`tools/extract_profile.py` can extract profile data from stock images; extraction
alone does not validate it on hardware.

## Build and run on the Ascent VRX

Start from working stock video. Replace `YOUR_VRX_IP` with the receiver's address;
root SSH access and daemon TCP port 50000 must be available.

```sh
# First build: install pinned dependencies and build the image.
./open8030 build --prepare

# Copy the image, stop stock services and leave Open8030 running.
./open8030 run YOUR_VRX_IP
```

No stock firmware image or receiver connection is needed to build. The packager
generates the container header and reserves an empty configuration region; the
receiver's original loader supplies its external JSON configuration at startup.
A board profile from [profiles/](profiles) is still required for RF operation.

Later builds need only `./open8030 build`. It builds the runtime and bootstrap,
packages `.local/open8030.img`, and verifies it against [baseline.json](baseline.json).
Repeated builds replace the generated image only after packaging succeeds.
Dependencies are pinned in [toolchain.json](toolchain.json) and
[requirements-build.txt](requirements-build.txt).

`run` creates a temporary directory on the receiver, copies the image and control
script, checks the original software/configuration, reloads the SDIO driver and
restarts the original video services. It reports the log directory and checks
replacement identity and RF link, then leaves Open8030 running until `stop` or
reboot. No separate keep/accept command is needed. **Check fresh camera video**
after startup; identity/link checks do not verify video. For host capture, see
[video verification](docs/status.md#video-verification).

If startup or the identity/link check fails, automatic rollback remains armed
and attempts to restore stock within the five-minute trial window. Stock firmware
files and boot scripts are never replaced.

Check status or return to stock:

```sh
./open8030 status YOUR_VRX_IP
./open8030 stop YOUR_VRX_IP
```

Run `stop` after startup has completed. Verify fresh stock video afterward.
Rebooting the receiver also restores stock. This is RAM-only operation;
persistent installation is not implemented.

If the camera area stays black despite live overlays, reboot into stock and
confirm a visible scene before running Open8030 again.

Local images, private inputs and saved session details stay in ignored `.local/`.
Use the same checkout and receiver address for `run` and `stop` so the
helper can find its session. Lab artifacts remain private. Preserve the release's
license notices when redistributing it. These commands target the tested Ascent VRX
baseline and reject mismatched images or receiver software.

## Telemetry

Transmitter status and flight-controller telemetry travel through the radio as
opaque host data. The receiver's original Linux backend and UI decode and display
it; the AR8030 does not parse MSP or transmitter-status records. See
[telemetry architecture and limits](docs/telemetry.md).

## Development

```sh
./open8030 test             # Native firmware suites and offline helper checks.
./open8030 qemu --prepare   # Build and exercise the protocol in QEMU.
```

QEMU needs no private profile and does not simulate RF or display camera video.
Omit `--prepare` after dependencies are installed. Build, test and QEMU commands
operate locally, except explicitly requested dependency downloads. Use `./open8030 --help` for the available commands.

Sources are in `src/` and `include/`; platform support is in `boards/`, `soc/` and
`dts/`; the bootstrap is in `bootstrap/`; tests are in `tests/`. `tools/` contains
the internal build and VRX control implementation. Generated outputs stay in `.local/`.

## Documentation

- [Architecture](docs/architecture.md): components, startup, memory layout and data flow.
- [Wireless protocol](docs/wireless-protocol.md): packet layouts, link management, adaptation, congestion control and error handling, with implementation limits.
- [Configuration and parameters](docs/configuration.md): inputs, supported JSON fields and CLI options.
- [Operation and troubleshooting](docs/operation.md): session behavior, logs, status and testing.
- [Telemetry](docs/telemetry.md): host-side decoding, transport and compatibility.
- [Validation status](docs/status.md): hardware coverage, limitations and HDMI capture instructions.

## License

Original code and documentation use the [MIT License](LICENSE).
See [third-party dependencies](THIRD_PARTY.md) for dependency and private-input boundaries.
