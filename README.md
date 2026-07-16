# EtherCAT → DDS Industrial Motion Gateway

A real-time gateway that bridges a **heterogeneous, multi-vendor EtherCAT
motion bus** to a **DDS** data plane, with a desktop digital-twin client.
It demonstrates the OT↔IT convergence pattern used in Industry 4.0 / "factory
of the future" deployments: a hard-real-time fieldbus control layer exposing
live data and accepting commands over modern pub/sub middleware.

## Hardware (real bus)

| Axis | Drive | Type | CiA 402 modes | Encoder | Supply |
|------|-------|------|---------------|---------|--------|
| 0 | Inovance **SV660N-S1R6I** + MS1H1 | AC servo | PP/PV/PT/HM/CSP/CSV/CST | 23-bit (8,388,608 cnt/rev) | 220 VAC 1ph |
| 1 | Leadshine **CL3C-EC507** + 57CM23-Z | closed-loop stepper | PP/PV/HM/CSP | 1000-line (4,000 cnt/rev) | 24–48 VDC |

Both are standard CoE / CiA 402 slaves with DC (SYNC0) support, driven by
[SOEM](https://github.com/OpenEtherCATsociety/SOEM) as the EtherCAT master.

## Architecture

```
 EtherCAT bus            Gateway (this repo)                 DDS data plane
 ┌──────────┐   PDO   ┌───────────────────────────────┐   ┌──────────────┐
 │ SV660N   │◀───────▶│ RT loop (SCHED_FIFO, 1 kHz)    │   │ Qt/ImGui     │
 │ CL3C-EC  │◀───────▶│  CiA402 SM · IMotionAxis       │   │ digital twin │
 └──────────┘         │        │  lock-free SPSC ring   │   │ + commands   │
                      │        ▼                        │   └──────────────┘
                      │ non-RT: Fast DDS pub/sub        │◀──────▶ (DDS)
                      └───────────────────────────────┘
        ┌──────────────┴───────────────┐
   SimAxis (software model)      SoemEtherCatAxis (real HW)
```

Key idea: everything above the driver speaks the `IMotionAxis` interface in
**normalized units (revolutions)**. `SimAxis` lets the whole pipeline run with
no hardware; `SoemEtherCatAxis` (added in M3) swaps in transparently. Per-axis
unit normalization is what makes a 4,000 cnt/rev stepper and an 8.3M cnt/rev
servo coordinate on the same bus.

## Build & run (M0 — no hardware, no extra deps)

```bash
cmake -B build && cmake --build build -j
./build/gateway        # runs the 2-axis sim demo
ctest --test-dir build # unit tests
```

## Roadmap

- **M0 — scaffold (done):** CiA 402 core, `SimAxis`, lock-free RT loop, console demo, tests.
- **M1 — motion:** trapezoidal/S-curve CSP profiles, CSV/CST, homing, multi-axis sync.
- **M2 — digital twin:** Qt/ImGui desktop client over DDS; latency/jitter benchmarks.
- **M3 — real hardware:** `SoemEtherCatAxis` (SOEM), PREEMPT-RT, DC sync; Fast DDS bridge.
- **M4 — industrialization:** fault/safe-state handling, YAML-driven config, Docker, CI.

Build flags for later milestones: `-DWITH_DDS=ON`, `-DWITH_SOEM=ON`.
