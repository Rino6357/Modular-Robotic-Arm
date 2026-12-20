# Modular 6-DOF Robotic Arm

A 6-DOF robotic arm built around a **distributed, modular electrical architecture**: every joint is actuated by a stepper motor and controlled by an **identical custom circular PCB** (1 PCB per joint) communicating over a daisy-chained **CAN bus** and **12 V power rail**.

> **Project Status:** PCB schematic and layout finalized in Altium Designer and queued for fabrication; preliminary RP2040 axis-node firmware and CAN protocol implemented; mechanical modeling (led by my Mechanical Engineering collaborator) nearly complete.

---

## System Architecture

Instead of routing six bundles of high-current stepper phase wires and encoder leads from a central control box through every moving joint, intelligence and power electronics live directly on the back of each actuator:

```
  [ Host Controller ]
           │  12V Power + CAN Bus (CAN_P / CAN_N)
           ▼
  ┌───────────────────┐     ┌───────────────────┐           ┌───────────────────┐
  │  Joint 1 Node     │────▶│  Joint 2 Node     │─── ... ──▶│  Joint 6 Node     │
  │  RP2040 + A4988   │     │  RP2040 + A4988   │           │  RP2040 + A4988   │
  │  AS5600 + CAN     │     │  AS5600 + CAN     │           │  AS5600 + CAN     │
  └───────────────────┘     └───────────────────┘           └───────────────────┘
```

- **One hardware design, six joints:** All six axis boards share identical schematics, BOM, and firmware (differentiated only by compile-time `NODE_ID=1..6`).
- **Minimal inter-joint harness:** Each board takes 12 V power (`XT60PW-M`) and chains `12 V`, `GND`, `CAN_P`, and `CAN_N` to the next board via a 4-pin pass-through connector (`J5`).
- **Closed-loop ready:** An `AS5600` 12-bit magnetic rotary encoder sits dead-center on the bottom layer of the circular PCB for direct coaxial alignment with a diametric magnet on the stepper motor shaft.

---

## Hardware Design (Altium Designer)

| Top 3D Render | Bottom 3D Render (Coaxial AS5600) |
| :---: | :---: |
| ![PCB 3D Top View](docs/images/3DTopView.png) | ![PCB 3D Bottom View](docs/images/3DBottomView.png) |

| 2D Copper & Silkscreen Layout | Full Schematic ([PDF](hardware/Robot_Arm.pdf)) |
| :---: | :---: |
| ![PCB Top Layout](docs/images/TopViewRobotArmPCB.png) | ![Full Schematic](docs/images/Schematic.png) |

### Key Subsystems & Component Selection

| Subsystem | Part | Design Notes |
| :--- | :--- | :--- |
| **MCU** | `RP2040` (`U3`) | Dual Cortex-M0+ with 16 MB QSPI Flash (`W25Q128JVSIQ`, `U2`), 12 MHz crystal (`ABM8-272-T3`, `X1`), Micro-USB (`J1`), and `BOOTSEL`/`RUN` buttons (`J2`, `J3`). |
| **Stepper Driver** | `A4988SETTR-T` (`U4`) | Microstepping bipolar driver (full to 1/16 step via `MS1`–`MS3`) with full `STEP`/`DIR`/`ENABLE`/`RESET`/`SLEEP` control and `100 µF` bulk `VBB` decoupling (`C21`). |
| **Magnetic Encoder** | `AS5600-ASOT` (`U6`) | 12-bit contactless rotary position sensor centered on the bottom layer, interfacing over I²C (`SDA Sense` / `SCL Sense` with `4.7 kΩ` pull-ups `R16`, `R17`). |
| **CAN Transceiver** | `SN65HVD234DR` (`U5`) | 3.3 V CAN transceiver with `120 Ω` termination (`R14`) and `J5` pass-through header (`+12V`, `CAN_P`, `CAN_N`, `GND`). Driven directly by RP2040 `PIO0` via `can2040`—no external SPI CAN controller IC required. |
| **Power Stage** | `NCP1117LPST33T3G` (`U1`) | 3.3 V LDO fed through Schottky OR-ing diodes (`MBR0520LT1G`, `D1`/`D2`) so logic can be powered from either USB `+5V` (bench flashing/debug) or the `+12V` `XT60` bus (`J6`). |

### Stepper Current-Limit Sizing

The `A4988` peak current limit is set in hardware using `50 mΩ` current-sense resistors (`R6`, `R7`) and a resistive divider (`R10 = 10 kΩ`, `R11 = 3 kΩ`) from the `3.3 V` rail:

$$V_{\text{ref}} = 3.3\text{ V} \times \frac{3\text{ k}\Omega}{10\text{ k}\Omega + 3\text{ k}\Omega} \approx 0.76\text{ V}$$

$$I_{\text{trip}} = \frac{V_{\text{ref}}}{8 \cdot R_s} = \frac{0.76\text{ V}}{8 \times 0.05\ \Omega} = 1.9\text{ A}$$

### PCB GPIO Allocation (`RobotArm.SchDoc`)

| Signal | RP2040 Pin | Target |
| :--- | :--- | :--- |
| `SDA Sense` / `SCL Sense` | `GPIO2` / `GPIO3` | `AS5600` I²C Encoder |
| `CANRX` / `CANTX` | `GPIO5` / `GPIO10` | `SN65HVD234DR` CAN Transceiver |
| `DIR` / `STEP` / `SLEEP` | `GPIO16` / `GPIO17` / `GPIO18` | `A4988` Stepper Driver |
| `RESET` / `MS3` / `MS2` / `MS1` / `ENABLE` | `GPIO22` / `GPIO23` / `GPIO24` / `GPIO25` / `GPIO29` | `A4988` Stepper Driver |

---

## Embedded Firmware & CAN Protocol

Preliminary axis-node firmware lives in [`firmware/node.c`](firmware/node.c) and [`firmware/can_protocol.h`](firmware/can_protocol.h) (written in C for the Raspberry Pi Pico SDK).

### Dual-PIO Real-Time Partitioning
To keep bus traffic and step timing completely deterministic without CPU bit-banging jitter:
- **`PIO0` (`can2040`):** Implements the CAN 2.0B controller directly in PIO state machines, interfacing with the `SN65HVD234DR` transceiver.
- **`PIO1` (`stepper.pio`):** Generates hardware-timed `STEP` pulses (`35` PIO cycles/pulse) with dynamic clock division supporting `55`–`20,000 steps/s` while keeping `STEP` pulse width safely above the `A4988`'s `1 µs` minimum.
- **Mid-Move Step Recovery:** On `STOP` or `ESTOP`, `stepper_halt()` disables `PIO1` and injects `IN X, 32` + `PUSH` instructions directly into the state machine to read back the remaining loop counter (`X`), preserving internal position tracking accurate to ±1 step even on immediate aborts.

### Custom 11-Bit CAN Arbitration Protocol (`can_protocol.h`)

Standard 11-bit identifiers are encoded as:

```c
CAN_ID = type * 8 + node
```

where `node = 0` broadcasts to all boards, `1..6` target individual joints, and lower `type` values automatically win hardware CAN bus arbitration:

| Type | ID Base | Direction | Payload (Little-Endian) | Purpose |
| :--- | :---: | :--- | :--- | :--- |
| `TYPE_ESTOP` | `0` | Host → All | 0 bytes | Immediate halt, disable `A4988`, enter `STATE_FAULT` |
| `TYPE_SYNC` | `1` | Host → All | 0 bytes | Start all `STATE_ARMED` joints simultaneously |
| `TYPE_STOP` | `2` | Host → Node | 0 bytes | Halt active/armed motion, return to `STATE_IDLE` |
| `TYPE_MOVE` | `3` | Host → Node | `int32 steps`, `uint16 rate`, `uint8 flags` (7 B) | Immediate move or armed move (`MOVE_FLAG_WAIT_SYNC`) |
| `TYPE_ENABLE` | `4` | Host → Node | `uint8 on` (1 B) | Enable/disable driver outputs; clears `STATE_FAULT` |
| `TYPE_CONFIG` | `5` | Host → Node | `uint8 setting`, `uint16 value` (3 B) | Configure microstep divisor (`1, 2, 4, 8, 16`) |
| `TYPE_STATUS` | `16` | Node → Host | `int32 position16`, `uint8 state`, `uint8 flags` (6 B) | State changes + `100 ms` heartbeat (`1/16`-step units) |

Coordinated 6-axis motion is achieved by staging moves onto each joint with `MOVE_FLAG_WAIT_SYNC` (transitioning nodes to `STATE_ARMED`) and issuing a single broadcast `TYPE_SYNC` frame so all axes begin stepping on the same bus event.

---

## Repository Structure

```
Modular-Robotic-Arm/
├── firmware/
│   ├── can_protocol.h          # Shared 11-bit CAN ID layout & packet definitions
│   └── node.c                  # RP2040 dual-PIO axis controller node firmware
├── hardware/
│   └── Robot_Arm.pdf           # Altium schematic & circular PCB fabrication view
└── docs/
    └── images/
        ├── 3DTopView.png       # 3D render — top component side
        ├── 3DBottomView.png    # 3D render — bottom coaxial AS5600 side
        ├── TopViewRobotArmPCB.png  # 2D PCB copper/silkscreen layout
        └── Schematic.png       # Rendered schematic sheet
```

---

## Roadmap

- [x] Finalize 6-DOF modular per-joint PCB schematic & layout in Altium Designer
- [x] Design 11-bit CAN protocol (`can_protocol.h`) and preliminary RP2040 dual-PIO node firmware (`node.c`)
- [ ] Fabricate, assemble, and bring up Rev 1 joint PCBs
- [ ] Update preliminary bench pin definitions in `node.c` to match Rev 1 PCB GPIO assignments (`GPIO2/3` I²C, `GPIO5/10` CAN, `GPIO16–29` A4988)
- [ ] Integrate `AS5600` I²C closed-loop encoder feedback and homing
- [ ] Build host-side 6-DOF inverse kinematics & trajectory planner over CAN
