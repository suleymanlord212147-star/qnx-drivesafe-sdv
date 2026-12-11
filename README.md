# QNX DriveSafe SDV v2.0 — Automotive Safety, CAN-Bus & ADAS Controller for QNX 8.0

> **QNX Global Hackathon Submission — `Automotive & Mobility`**  
> Deterministic ADAS Autonomous Emergency Braking (AEB), live 8-byte CAN-Bus frame sniffer, Time-to-Collision (TTC) / ASIL-D state machine, and ISO 26262 `/proc` ECU watchdog running natively on **QNX Neutrino 8.0** (`x86_64` & `aarch64le`).

---

## Key Capabilities (v2.0)

- **Native QNX Resource Manager (`/dev/drivesafe`):** Exposes live SDV state directly inside QNX Neutrino (`cat /dev/drivesafe`).
- **20 Hz ADAS & Live CAN-Bus Frame Sniffer:** Streams 8-byte hex CAN frames (`0x101 POWERTRAIN_RPM`, `0x204 ADAS_LIDAR_OBJ`, `0x310 AEB_HYDRAULIC_CMD`, `0x420 EV_BMS_THERMAL`, `0x502 LANE_KEEP_ASSIST`) with live decoded values.
- **Real-Time TTC & ASIL-D State Machine:** Computes Time-to-Collision (`TTC`) continuously and transitions across `NOMINAL`, `FCW_ADVISORY`, `AEB_CRITICAL`, and `ASIL_D_FAILSAFE`.
- **Deterministic Pulse AEB Actuator (`MsgSendPulse` + `ClockCycles()`):** Measures sub-millisecond end-to-end brake actuation latency when an obstacle is injected.
- **ISO 26262 ECU `/proc` Watchdog (`DCMD_PROC_INFO` + `DCMD_PROC_MAPDEBUG_BASE`):** Scans live QNX ECU processes (`procnto-smp-instr`, `drivesafe_x86_64`, `io-sock`, `devb-eide`) and recovers from injected faults.
- **DriveSafe SDV Cockpit (`host/server.py` + `host/index.html`):** Digital instrument cluster, speed/brake telemetry chart, CAN-Bus hex sniffer table, and 1-click blackbox JSON export.

---

## Step 1: Source QNX SDP 8.0 & Build (`qcc`)

```bash
source ~/qnx800/qnxsdp-env.sh
cd target
make clean && make
file drivesafe_x86_64 drivesafe_aarch64le
```

---

## Step 2: Boot QNX 8.0 QEMU Target & Deploy

```bash
source ~/qnx800/qnxsdp-env.sh
mkdir -p /tmp/qnx8_drivesafe_vm && cd /tmp/qnx8_drivesafe_vm
mkqnximage --type=qemu --arch=x86_64 --noprompt --build

qemu-system-x86_64 \
  -m 1024 -smp 2 --cpu max -nographic \
  -kernel output/ifs.bin \
  -drive file=output/disk-qemu.vmdk,if=ide,id=drv0 \
  -netdev user,id=net0,hostfwd=tcp::2222-:22,hostfwd=tcp::9200-:9200 \
  -device virtio-net-pci,netdev=net0 \
  -object rng-random,filename=/dev/urandom,id=rng0 \
  -device virtio-rng-pci,rng=rng0
```

Deploy and run on QNX 8.0:

```bash
scp -P 2222 target/drivesafe_x86_64 root@127.0.0.1:/tmp/drivesafe_x86_64
ssh -p 2222 root@127.0.0.1 "uname -a && chmod +x /tmp/drivesafe_x86_64 && /tmp/drivesafe_x86_64 &"
```

---

## Step 3: Verify Native `/dev/drivesafe` & Launch Cockpit UI

1. **Read the QNX Resource Manager inside QNX 8.0:**
   ```bash
   ssh -p 2222 root@127.0.0.1 "ls -l /dev/drivesafe && cat /dev/drivesafe"
   ```

2. **Query the live QNX 8.0 HTTP Telemetry endpoint (`:9200`):**
   ```bash
   curl -s http://127.0.0.1:9200/
   ```

3. **Launch the DriveSafe SDV Cockpit UI (`http://127.0.0.1:8888`):**
   ```bash
   cd host
   python3 server.py
   ```
   Open `http://127.0.0.1:8888` in your browser to monitor live CAN-FD frames, TTC/ASIL-D state, and trigger obstacle/AEB braking tests on QNX 8.0.

---

## License

Released under the [MIT License](LICENSE).
