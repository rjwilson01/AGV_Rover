# Inter-chassis CAN FD comms (2026-12-06, rev 2)

Repo: rjwilson01/AGV_Rover. Concept sizing only; nothing built or bench-tested. Bit-time figures are my estimates from standard CAN FD frame structure (11-bit ID) and should be checked against the chosen transceiver/controller.

## Changes in rev 2

- Kinematics loop rate is **TBD (Hz)**. 500 Hz is a placeholder for sizing only.
- GPS and camera moved out of the fast kinematic frame into a new **slow kinematics** frame (`0x200 + Node_ID`). Their rates are also TBD (placeholders below).
- Added a **TBD attachment frame** (`0x300 + Node_ID`) for pumps, sprayer, mower and similar.

## Bus assumptions

- CAN FD, 11-bit IDs, bit-rate switching on.
- Nominal (arbitration) rate 1 Mbit/s, data rate 5 Mbit/s.
- 6 chassis, one shared bus running through the drawbars.
- Every chassis runs identical firmware. Only the Node ID differs.

## Traffic budget (placeholder rates, 6 chassis)

| Stream | ID | Payload (DLC) | Rate per chassis | Frame time | Load |
|---|---|---|---|---|---|
| Kinematics (fast) | 0x100 + ID | 32 B used, 48 B DLC | **TBD** (placeholder 500 Hz) | about 115 us | about 34.5% at 500 Hz |
| Slow kinematics (GPS, camera) | 0x200 + ID | 24 B used and DLC | **TBD** (placeholder 30 Hz) | about 78 us | about 1.4% at 30 Hz |
| Attachment | 0x300 + ID | **TBD** (placeholder 8 B) | **TBD** (placeholder 10 Hz) | about 52 us | about 0.3% at 10 Hz |
| Health | 0x400 + ID | 50 B used, 64 B DLC | 10 Hz | about 141 us | about 0.8% |
| Total at placeholders | | | | | about 37% |

Sizing rule: the fast kinematic load is about 6.9% per 100 Hz of loop rate (6 chassis x 115 us). The earlier 42% figure was the old 64 B frame at 500 Hz; moving GPS/camera out lets the frame drop to 48 B. The load is only a few percent for the slow streams, so the loop rate is the number that drives the bus. Keep the total under about 50% to leave room for e-stop, time sync, commands and commissioning. Fast kinematic load limit at that budget is about 600 Hz with 6 chassis; fewer chassis or a 32 B frame (16 channels, no spare) gives more.

Frame time = about 32 bits at 1 Mbit/s + data-phase bits at 5 Mbit/s.

## Sensor assignment (per chassis)

Assumed: "accel (rotation and velocity)" means 3-axis accelerometer plus 3-axis gyro; "front/back" means one of each at each end of the bar pair.

| Group | Channels | Frame |
|---|---|---|
| Cable strain | 4 | Kinematics |
| Drawbar length (front, back) | 2 | Kinematics |
| Drawbar angle (front, back) | 2 | Kinematics |
| Wheel speed | 2 | Kinematics |
| Accelerometer x, y, z | 3 | Kinematics |
| Gyro x, y, z | 3 | Kinematics |
| GPS x, y, z (RTK, one chassis only; see RTK GPS section) | 3 | Slow kinematics |
| Camera relative roll, pitch, yaw (ball joint angles; main camera output, 2026-12-08) | 3 | Slow kinematics |
| Camera relative position x, y, z (cross-check against the bar length sensors) | 3 | Slow kinematics |
| Battery voltage, one per 54 V pack (4 dual-voltage 18 V / 54 V packs) | 4 | Health |
| Total | 29 | |

- Kinematics: 16 channels (32 B), plus rolling counter and flags, 8 spare slots, 48 B DLC.
- Slow kinematics: 9 channels (18 B: GPS xyz, camera roll/pitch/yaw, camera xyz), plus GPS age, camera age and counter + flags (3 words), 24 B DLC.
- Health: 4 battery voltages (one per 54 V pack) plus 21 spare slots for pack currents, temps, status and faults (25 slots, 50 B). Per-cell data would only be available if the pack's own electronics expose it (not checked).

## RTK GPS (one chassis only)

RTK GPS is only used on one chassis. The other chassis boards still have the GPS chip fitted (left in), but it is not used.

- Same firmware on every board: GPS is a configuration option, not a separate build. The receiver is enabled only on the chassis that has the RTK antenna. Detect it at boot (receiver answers on its UART) or use a config bit set at commissioning. Unused chips stay powered down so they add no traffic or power draw.
- The frame layout does not change. Chassis without active GPS send GPS_PRESENT = 0 and invalid words (the cost is a few bytes of an already small frame, about 1.2% bus load at the 30 Hz placeholder, so a separate GPS frame is not worth the complexity).
- **Do not hard-code "GPS is on Node 1".** The RTK chassis is fixed to the hardware, but Node_ID is position in the train and changes after a lead swap or re-enumeration. Consumers find the GPS source by scanning for GPS_PRESENT = 1 in the 0x200 frames.
- The positions of the other chassis come from the one GPS fix plus the measured drawbar geometry (bar length, bar angle), camera relative positions and kinematics, not from their own GPS. This is a dependency for the state estimator: GPS gives one absolute anchor, everything else is relative. Note the 0x200 + Node_ID of the GPS chassis varies with train order, so the estimator needs to know which chassis carries the antenna.
- RTK correction data (RTCM from a base or NTRIP) goes to that receiver over its own link, not over the CAN bus. Since the WiFi antenna is on the same chassis (see Gateway chassis below), the corrections can arrive over that WiFi link and go straight to the receiver on the same board. If corrections ever need to be forwarded over CAN, that is a new frame and would add load.
- A GPS-present chassis also reports fix quality in the slow frame so the estimator can fall back to dead reckoning when RTK drops to float or no fix.

## Gateway chassis (WiFi to base + RTK GPS)

Only one chassis transmits back to base over WiFi, and the GPS antenna and the WiFi antenna are both on that same chassis. Call it the gateway chassis. It is fixed by hardware, not by train position, so like the GPS source its Node_ID can change after a lead swap and nothing should assume it is Node 1.

- Role: it listens to every CAN frame on the bus (all 6 chassis) and forwards what base needs over WiFi. It also receives commands from base and puts them on the bus (for example 0x700 commands and attachment commands).
- Bus load: forwarding CAN to WiFi adds no CAN traffic. Commands from base add a little, within the 0x700 and 0x300 budgets. The WiFi link needs to carry the full fast kinematic stream (6 x 500 Hz placeholder, about 34 B per frame plus overhead) if base wants everything, otherwise decimate before sending. Decide what base needs (full rate logging or reduced telemetry).
- Same firmware on every board: the gateway/WiFi role is enabled by the same kind of config option as the RTK GPS. Boards without the antenna have the radio disabled.
- Co-location helps: the RTK corrections arrive over the same WiFi link and feed the same chassis' GPS receiver, and the GPS fix goes straight into the telemetry stream to base.
- Single point of failure: if the gateway chassis loses WiFi, power, or CAN, base loses everything, and RTK corrections stop. Define what the train does on loss of link (continue, stop, or return) and add a heartbeat from base to the gateway, relayed on CAN, so the other chassis can tell the difference. A WiFi loss must not stop the CAN bus. E-stop on 0x00x must work with or without the base link.
- Antenna placement: the GPS and WiFi antennas share a chassis, so keep them clear of the drawbar, cables and motors, and check for interference between the 2.4/5 GHz WiFi and the GNSS receiver.
- Range: WiFi range limits how far the train can go from base. TBD (LTE or a longer range link is the alternative).

## CAN ID map

Lower ID wins arbitration, so safety and sync sit lowest.

| ID | Use |
|---|---|
| 0x000-0x00F | E-stop / fault broadcast (highest priority) |
| 0x010 | Time-sync broadcast from the lead (timestamps the fast kinematic frames) |
| 0x100 + Node_ID | Kinematics (loop rate TBD) |
| 0x200 + Node_ID | Slow kinematics: GPS, camera (rate TBD) |
| 0x300 + Node_ID | Attachment status/command (TBD) |
| 0x400 + Node_ID | Health (10 Hz) |
| 0x700 + Node_ID | Commands to a chassis (cable/bar setpoints) |
| 0x7E0-0x7EF | Node-ID enumeration / commissioning |

Node_ID is 1 to N (N up to 15 with this map). Receivers decode by `id & 0xFF` and `id & 0x700`, so the same firmware serves every chassis.

### Payload layouts (little-endian int16, fixed scaling in a shared header file)

- **Kinematics 0x100:** strain x4, bar length x2, bar angle x2, wheel speed x2, accel xyz, gyro xyz, 8 spare, last word = rolling counter + validity flags.
- **Slow kinematics 0x200:** GPS xyz, camera roll/pitch/yaw, camera xyz, GPS age, camera age, rolling counter + flags. Age fields let consumers tell a stale sample from a new one. Camera and GPS coordinate frames and scaling are TBD. Flags include **GPS_PRESENT** and a GPS fix quality field (none / float / RTK fixed). On the five chassis without an active RTK receiver the GPS words are sent as an invalid sentinel (0x8000) with GPS_PRESENT = 0.
- **Attachment 0x300:** TBD. Proposed header, then type-specific data:
  - byte 0: attachment type ID (table below)
  - byte 1: state (absent, idle, running, fault)
  - bytes 2+: type-specific status (flow, pressure, tank level, blade speed, current) and setpoint/enable commands
- Attachments are powered two ways (2026-12-10): type A from the instrument pack, isolated from the chassis so as not to tie the signal ground to the frame (the sprayer); type B self-contained with its own battery, grounded to the chassis, with an isolated interface to the instrument side (the mower). A type B attachment should have a hard-wired isolated e-stop input as well as the CAN broadcast, and an isolated CAN transceiver or opto-isolated signals. See the assembly spec list, 13b.
- Spray attachment (2026-12-09): keep the real-time nozzle switching local to a sprayer controller; the attachment frame carries enable and mode, setpoints, tank level, pump status and faults. At 1.22 m/s, 25 mm spatial resolution needs about 49 Hz of switching, so the 10 Hz placeholder is only enough for status and settings. Sending a 64 nozzle mask over CAN at 50 Hz would be about 1.6% of the bus across 6 chassis.
- Whether attachments are sent from the chassis that carries them or from a separate controller on the bus is TBD. The ID uses the carrying chassis Node_ID, so two attachments on one chassis would need a sub-ID byte.

### Attachment type IDs (TBD)

| Type ID | Attachment |
|---|---|
| 0 | None |
| 1 | Pump (TBD) |
| 2 | Sprayer (TBD) |
| 3 | Mower (TBD) |
| 4-255 | Reserved |

Open questions for attachments: is it a command channel as well as status, safety interlocks (does an e-stop on 0x00x force attachments off), power source and current limits, and expected rate. Keep attachment commands behind the e-stop and below kinematics in priority.

## Assigning the Node ID

Needed: identical firmware, no per-board flashing, and it must survive the lead swap to the caboose for reverse (open item 3 in the handoff).

Options:

1. **DIP or rotary switch per chassis.** Simplest and most robust, but easy to set wrong, and a lead swap means resetting.
2. **Daisy-chain enumeration (recommended).** One extra wire (ENUM) runs through each drawbar connector, in on the front, out on the back.
   - At power-up every node holds ENUM-out low and listens on 0x7E0.
   - The lead (the node with no valid ENUM-in) takes ID 1, then releases its ENUM-out.
   - The next node sees ENUM-in go high, requests the next ID (lead replies with the next free number), stores it in RAM and releases its own ENUM-out.
   - Repeat down the train. The last node sees no neighbour, which gives the chain length N.
   - For reverse, the caboose becomes the lead and the chain is re-enumerated from the other end. IDs are position in the train, not fixed to hardware.
3. **Per-board unique chip ID plus lead-assigned table.** Works without an extra wire but needs a way to learn physical order, so it only helps combined with option 2.

Back it with a 3-bit DIP strap as a fallback/override, and a check: if two nodes report the same ID, or the chain length disagrees with the strap, raise a fault on 0x00x.

Wiring consequences:

- Bus termination: only the two end chassis should be terminated. Make termination switchable by firmware (a node with no ENUM-in or no ENUM-out neighbour enables its 120 ohm). Changing the train length then needs no hardware change.
- Drawbar connector carries CAN_H, CAN_L, ENUM, the instrument pack's 54 V positive (the emergency inter-chassis supply, 2026-12-09) and the signal ground, which is tied to the chassis frame only at the one star point on the GPS chassis (frames bonded together, motors grounded to the chassis, motor side opto-isolated). Health frame spare slots should carry fuse blown flags and whether the inter-chassis feed is present. Ground scheme: see the assembly spec list, section 11. Keep stub lengths short and use a daisy-chain, not a star, at 5 Mbit/s.
- Re-enumerate on any connector disconnect (ENUM-in drops) and stop the train if it fails.

## Open items / to verify

- **Decide the fast kinematics loop rate (Hz).** Drives bus load (about 6.9% per 100 Hz at 6 chassis) and the sensor sampling and control design.
- Decide GPS and camera update rates (placeholders only). RTK is typically 1-10 Hz.
- Confirm which chassis carries the RTK GPS and WiFi antennas (the gateway chassis), and how the boot/config flag enables each. The correction link now ends at that chassis.
- Gateway: what telemetry goes to base and at what rate, what commands come back, behaviour on WiFi loss, WiFi range, and GNSS/WiFi antenna isolation.
- State estimator: how GPS on one chassis is combined with the relative chain measurements, and what it does when RTK drops out.
- Define the attachment frame: types, payloads, rate, commands and safety interlocks.
- Confirm transceivers rated for 5 Mbit/s (CAN FD, SIC if possible) and that the controller MCU has CAN FD with TDC for the data phase.
- Measure real cable/connector capacitance across the drawbar joints; pitch/yaw/roll flexing may force a lower data rate.
- Decide whether the fast kinematic frame is consumed by all nodes or only by the lead/central estimator (still broadcast on CAN, but affects who runs the control loop).
- Add the bus load and ID map to the README changelog when this goes into the repo.
