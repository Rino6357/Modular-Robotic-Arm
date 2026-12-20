# Modular 6-DOF Robotic Arm

A 6-degree-of-freedom (6-DOF) robotic arm designed around a **distributed, modular electrical architecture**. Rather than routing six heavy bundles of motor and sensor cables from a central control box through every moving joint, each joint carries its own **identical custom circular PCB** that handles motor driving, angle sensing, and network communication locally—linking all six joints over a single daisy-chained **CAN bus** and **12 V power rail**.

---

## System Architecture

Traditional hobby and desktop robotic arms wire every stepper motor and encoder back to one mainboard at the base, making harnesses bulky and fragile as joints rotate. Moving the electronics directly onto the back of each actuator reduces inter-joint cabling to just four conductors (**12 V**, **GND**, **CAN_H**, **CAN_L**) while letting all six axes share a single hardware design and firmware codebase.

```
  [ Host Controller ]
           │  12V Power + CAN Bus
           ▼
  ┌───────────────────┐     ┌───────────────────┐           ┌───────────────────┐
  │  Joint 1 Node     │────▶│  Joint 2 Node     │─── ... ──▶│  Joint 6 Node     │
  │  RP2040 + A4988   │     │  RP2040 + A4988   │           │  RP2040 + A4988   │
  │  AS5600 + CAN     │     │  AS5600 + CAN     │           │  AS5600 + CAN     │
  └───────────────────┘     └───────────────────┘           └───────────────────┘
```

---

## Custom Per-Joint PCB (Altium Designer)

| Top 3D Render | Bottom 3D Render (Coaxial Encoder) |
| :---: | :---: |
| ![PCB 3D Top View](docs/images/3DTopView.png) | ![PCB 3D Bottom View](docs/images/3DBottomView.png) |

| 2D Copper & Silkscreen Layout | Full Schematic ([PDF](hardware/Robot_Arm.pdf)) |
| :---: | :---: |
| ![PCB Top Layout](docs/images/TopViewRobotArmPCB.png) | ![Full Schematic](docs/images/Schematic.png) |

Each circular board mounts directly behind a joint's stepper motor, keeping high-current motor traces short while placing the rotary sensor directly on-axis with the shaft:

- **Microcontroller (`RP2040`):** Dual-core ARM Cortex-M0+ paired with 16 MB of external QSPI flash, a 12 MHz crystal oscillator, Micro-USB for flashing and serial debugging, and dedicated `BOOTSEL`/`RUN` switches.
- **Stepper Power Stage (`A4988`):** Bipolar microstepping driver supporting full-step down to 1/16-step resolution with full firmware control over `STEP`, `DIR`, `ENABLE`, `RESET`, `SLEEP`, and `MS1`–`MS3`. Hardware current limiting is tuned to **1.9 A** using `50 mΩ` sense resistors and a `0.76 V` reference divider ($I_{\text{trip}} = \frac{V_{\text{ref}}}{8 R_s} = \frac{0.76\text{ V}}{8 \times 0.05\ \Omega} = 1.9\text{ A}$), backed by `100 µF` bulk decoupling on the 12 V motor rail.
- **Coaxial Magnetic Encoder (`AS5600`):** 12-bit contactless rotary position sensor positioned dead-center on the bottom side of the PCB to read a diametric magnet on the stepper shaft over I²C, enabling closed-loop angle feedback without mechanical couplings.
- **Daisy-Chained CAN Bus (`SN65HVD234`):** 3.3 V CAN transceiver with 120 Ω bus termination and a 4-pin pass-through header carrying both CAN signals and 12 V power to the next joint board. Driving the transceiver directly from the RP2040's programmable I/O removes the need for a separate external CAN controller IC.
- **Dual-Source Power Distribution:** 12 V power enters via an `XT60` connector, while Schottky OR-ing diodes feed an `NCP1117` 3.3 V linear regulator from either USB 5 V (for safe bench flashing without motor power) or the 12 V rail.

---

## Embedded Firmware & CAN Protocol

Each joint runs the same C firmware built on the Raspberry Pi Pico SDK ([`firmware/node.c`](firmware/node.c), [`firmware/can_protocol.h`](firmware/can_protocol.h)), assigned its joint address (`1`–`6`) at compile time via `-DNODE_ID`.

### Dual-PIO Real-Time Timing
To prevent network traffic from disrupting motor motion, time-critical tasks are offloaded to both of the RP2040's hardware Programmable I/O (PIO) blocks:

- **CAN Bus on `PIO0` (`can2040`):** Handles CAN 2.0B framing directly in hardware state machines alongside the `SN65HVD234` transceiver.
- **Stepper Pulses on `PIO1` (`stepper.pio`):** Generates jitter-free `STEP` pulses across **55 to 20,000 steps/s** via dynamic clock division while keeping pulse widths safely above the `A4988`'s `1 µs` minimum.
- **Exact Mid-Move Position Recovery:** If a joint receives a `STOP` or emergency stop mid-motion, the firmware halts `PIO1` and reads the remaining loop counter directly out of the state machine's `X` scratch register, keeping internal position accounting accurate to within ±1 step.

### Custom 11-Bit CAN Arbitration Protocol

Messages use standard 11-bit CAN IDs packed as `CAN_ID = type * 8 + node` (`node = 0` for broadcast, `1`–`6` for joints). Because lower CAN IDs automatically win hardware bus arbitration, safety and synchronization commands preempt routine telemetry:

| Message | Priority Base | Direction | Payload | Function |
| :--- | :---: | :--- | :--- | :--- |
| `ESTOP` | `0` | Host → All | 0 B | Immediate halt, disable driver outputs, enter `FAULT` state |
| `SYNC` | `1` | Host → All | 0 B | Trigger all `ARMED` joints to begin stepping simultaneously |
| `STOP` | `2` | Host → Node | 0 B | Halt active or armed motion and return to `IDLE` |
| `MOVE` | `3` | Host → Node | 7 B | Target steps, step rate, and optional `WAIT_SYNC` flag |
| `ENABLE` | `4` | Host → Node | 1 B | Enable or disable motor outputs (also clears `FAULT`) |
| `CONFIG` | `5` | Host → Node | 3 B | Update microstepping divisor (`1`, `2`, `4`, `8`, `16`) |
| `STATUS` | `16` | Node → Host | 6 B | Position in normalized `1/16`-step units, state, and `100 ms` heartbeat |

For coordinated 6-axis motion, the host pre-loads each joint with a `MOVE` command flagged `WAIT_SYNC`, waits for each board to report `ARMED`, and broadcasts a single `SYNC` frame so every axis starts moving in lockstep.

### Building the Firmware

Requires the [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk) (`PICO_SDK_PATH` set), CMake, and `arm-none-eabi-gcc`:

```bash
cd firmware
cmake -B build -DNODE_ID=1
cmake --build build
```

This builds both `build/node.uf2` (for joint `NODE_ID=1..6`) and `build/host.uf2` (USB-serial ↔ CAN bus host controller) using the custom `robot_arm_node` board configuration (16 MB QSPI flash, USB stdio enabled, no LED conflict on `GP25`). Hold `BOOTSEL` while connecting Micro-USB and drop the `.uf2` onto the `RPI-RP2` drive.

---

## Repository Structure

```
Modular-Robotic-Arm/
├── firmware/
│   ├── CMakeLists.txt                  # Pico SDK build for node.uf2 & host.uf2
│   ├── pico_sdk_import.cmake           # Standard Pico SDK CMake loader
│   ├── boards/
│   │   └── robot_arm_node.h            # Custom Rev 1 PCB board header (16 MB flash)
│   ├── can_protocol.h                  # Shared 11-bit CAN ID & packet definitions
│   ├── can_bus.h / can_bus.c           # PIO0 can2040 wrapper & ISR-safe RX queue
│   ├── stepper.pio                     # PIO1 35-cycle STEP pulse generator
│   ├── as5600.h / as5600.c             # I2C driver for coaxial AS5600 encoder
│   ├── node.c                          # RP2040 dual-PIO joint controller firmware
│   ├── host.c                          # USB-serial to CAN host CLI controller
│   └── third_party/can2040/            # Software CAN 2.0B controller for RP2040 PIO
├── hardware/
│   ├── Robot_Arm.pdf                   # Full Altium schematic & PCB fabrication sheet
│   ├── fabrication/
│   │   └── gerbers/                    # RS-274X Gerber layers & NC drill files
│   ├── assembly/
│   │   ├── BOM_RobotArm.csv            # Bill of Materials (GitHub-viewable CSV)
│   │   ├── BOM_RobotArm.xlsx           # Bill of Materials (Altium Excel export)
│   │   └── Pick_Place_RobotArm.csv     # SMT Pick & Place coordinates
│   └── reports/
│       ├── Design_Rule_Check_RobotArm.drc   # Altium DRC report (0 violations)
│       └── Design_Rule_Check_RobotArm.html  # Formatted Altium DRC report
└── docs/
    └── images/
        ├── 3DTopView.png               # 3D PCB render — top component side
        ├── 3DBottomView.png            # 3D PCB render — bottom coaxial AS5600 side
        ├── TopViewRobotArmPCB.png      # 2D copper & silkscreen layout
        └── Schematic.png               # High-resolution schematic view
```
