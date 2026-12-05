# Ground controller desktop app

The Qt application supports two links selected in the **Link** dropdown:

- **USB serial / ESP-NOW**: USB to `../ground/ground.ino`, which bridges to
  `../vehicle/vehicle.ino`. Reflash both ESP32 boards together.
- **Ethernet / Nucleo H753ZI**: direct TCP to the Zephyr firmware in
  `../nucleo/`, with FILL/SRV/IGN driven by the Nucleo.

See the [root README](../README.md) for safety and telemetry details and the
[Nucleo README](../nucleo/README.md) for build, flashing, wiring, and network
setup. Do not run both links against the same outputs.

## Run / build

```bash
cd controller
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python src/ground_controller.py
python -m unittest discover -s tests -v
```

A desktop environment with Qt and OpenGL libraries is required. Build scripts
`build_linux.sh`, `build_windows.ps1`, and `build_macos_arm.sh` use PyInstaller;
build on the target OS. The executable writes telemetry under the launch
working directory unless `GSE_DATA_DIR` is set. The loopback TCP tests and UI
tests skip automatically if Qt or its native libraries are unavailable; the
protocol, LIVE-state, and telemetry tests still run.

## Operation

1. For ESP-NOW, connect ground over USB, refresh ports, select it and connect.
   `PING` / `PONG` checks the USB bridge, not the vehicle radio or output state.
   For Nucleo, select **Ethernet / Nucleo H753ZI**, verify the Nucleo IP
   (`192.168.10.2`) and Nucleo TCP server port (`14551`), then connect. The OS
   chooses the laptop's TCP source port. Configure the wired adapter as
   described in the Nucleo README. Ethernet `PONG` confirms the laptop-to-Nucleo
   TCP path; command ACKs appear in the link log.
2. Open the **TELEMETRY** panel to see recent records live; closing it does not
   stop recording. CSV is appended in `data/telemetry.csv`; see root README.
   Disconnecting or closing the controller requests ALL OFF first and gives
   Ethernet flushes the TCP write before closing the connection; this is a
   best-effort command, not a hardware safety guarantee.
3. Set FILL and SRV open targets in microseconds (500–2500). These values are
   sent with the next actuation, including SRV opening on ignition. Set and
   verify endpoints with horns detached.
4. TEST retains individual FILL/SRV controls, combined pulse/close, and IGN
   pulse/reset. LIVE hides the SRV and combined-servo control rows; ALL OFF
   remains available. LIVE opens SRV only through IGN ON.
   Switching modes requests ALL OFF.
5. LIVE FILL OPEN starts its countdown. At zero an alert sounds but FILL stays
   open. Close or extend manually. While FILL is commanded open, IGN ARM and
   IGN ON are greyed out, including after the FILL timer expires. With FILL and
   SRV closed, arm IGN and wait for the countdown. IGN ON commands ignition **and SRV open** together.
   IGN OFF resets ignition but does not close SRV; use ALL OFF in LIVE.

The desktop's states and countdowns are optimistic; they are not a hardware
readback. Rejections appear in the log but do not automatically reconcile the
local state, and ACKs may be lost if the connection drops. TCP provides ordered
reliable delivery while connected; the Nucleo token filter prevents a repeated
token from re-running a TEST pulse after reconnect. Never infer safe hardware
state from this UI. Use physical interlocks, test without an igniter, and verify on actual
hardware.
