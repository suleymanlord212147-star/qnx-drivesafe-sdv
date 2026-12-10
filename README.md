# QNX DriveSafe SDV — Automotive & Mobility Safety Controller

> **QNX Global Hackathon Submission (`Automotive & Mobility`)**  
> Deterministic ADAS Autonomous Emergency Braking (AEB), CAN-Bus telemetry, and ISO 26262 `/proc` watchdog running natively on **QNX Neutrino 8.0** (`x86_64` & `aarch64le`).

## Architecture
- **Native QNX Resource Manager (`/dev/drivesafe`)**: Exposes live vehicle state directly inside QNX Neutrino.
- **20 Hz ADAS & CAN-Bus Loop**: Simulates vehicle speed, RPM, EV battery SoC/temperature, LiDAR obstacle distance, lane offset, and hydraulic brake pressure.
- **Deterministic Pulse AEB Actuator (`MsgSendPulse` + `ClockCycles()`)**: Measures exact sub-millisecond end-to-end brake actuation latency when an obstacle is injected.
- **ISO 26262 Watchdog (`DCMD_PROC_INFO`)**: Monitors `/proc/<pid>/as` thread & CPU health and transitions to `FAIL_SAFE` with automatic recovery on fault injection.
- **DriveSafe Cockpit (`host/server.py` + `host/index.html`)**: Real-time digital instrument cluster, 40s speed/brake SVG telemetry chart, and interactive fault/obstacle injection controls.

## Build & Run (QNX SDP 8.0)
```bash
source ~/qnx800/qnxsdp-env.sh
cd target && make
# On QNX 8.0 target:
/data/bin/drivesafe_sdv &
cat /dev/drivesafe
# On Host:
python3 host/server.py   # Open http://127.0.0.1:8888
```
