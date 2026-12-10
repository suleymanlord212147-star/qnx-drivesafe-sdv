# QNX DriveSafe SDV v2.0 — Automotive Safety, CAN-Bus & ADAS Controller

> **QNX Global Hackathon Submission (`Automotive & Mobility`)**  
> Deterministic ADAS Autonomous Emergency Braking (AEB), live 8-byte CAN-Bus frame sniffer, Time-to-Collision (TTC) / ASIL-D state machine, and ISO 26262 `/proc` ECU watchdog running natively on **QNX Neutrino 8.0** (`x86_64` & `aarch64le`).

## Key Capabilities (v2.0)
- **Native QNX Resource Manager (`/dev/drivesafe`)**: Exposes live SDV state directly inside QNX Neutrino (`cat /dev/drivesafe`).
- **20 Hz ADAS & Live CAN-Bus Frame Sniffer**: Streams 8-byte hex CAN frames (`0x101 POWERTRAIN_RPM`, `0x204 ADAS_LIDAR_OBJ`, `0x310 AEB_HYDRAULIC_CMD`, `0x420 EV_BMS_THERMAL`, `0x502 LANE_KEEP_ASSIST`) with live decoded values.
- **Real-Time TTC & ASIL-D State Machine**: Computes Time-to-Collision (`TTC`) continuously and transitions across `NOMINAL`, `FCW_ADVISORY`, `AEB_CRITICAL`, and `ASIL_D_FAILSAFE`.
- **Deterministic Pulse AEB Actuator (`MsgSendPulse` + `ClockCycles()`)**: Measures sub-millisecond end-to-end brake actuation latency when an obstacle is injected.
- **ISO 26262 ECU `/proc` Watchdog (`DCMD_PROC_INFO` + `DCMD_PROC_MAPDEBUG_BASE`)**: Scans live QNX ECU processes (`procnto-smp-instr`, `drivesafe_sdv`, `io-sock`, `devb-eide`) and automatically recovers from injected faults.
- **DriveSafe SDV Cockpit (`host/server.py` + `host/index.html`)**: Digital instrument cluster, 40s speed/brake SVG chart, CAN-Bus hex sniffer table, ECU `/proc` monitor, and 1-click blackbox JSON export.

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
