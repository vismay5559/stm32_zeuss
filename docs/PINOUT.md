# Zeus pinout — every wire into the STM32

The soldering reference. One table per sensor, plus the supply rails and the
traps that are not obvious from a silkscreen.

Board: **NUCLEO-H7S3L8** (MB1737), STM32H7S3L8H6. Header positions are from
UM3276, the board's user manual.

**This file is derived from `nexus_first.ioc` and the drivers.** If it ever
disagrees with them, they are right and this is a bug. The authoritative
sources are, per peripheral: `Appli/App/enc_as5047p.h`, `Appli/App/imu_bno085.c`,
`Appli/App/act_odrive.c`.

A note on headers: **CN7, CN8, CN9 and CN10 are the Zio connectors** — female,
fitted from the factory. **CN11 and CN12 are the ST morpho headers**, which
UM3276 §8.2 says are *not soldered by default*. Where a signal is reachable on
both, the Zio position is given first.

---

## Supply

| Rail | Header | Notes |
|---|---|---|
| **3V3** | CN8 pin 7 | From the U16 regulator, 1.3 A shared with the board itself. Clean. |
| **5V** | CN8 pin 9 | The raw eFuse rail. Ceiling is whatever ST-LINK negotiated — watch **LD9**: green is fine, orange means the USB port cannot supply what the board asked for. |
| **GND** | CN8 pins 11, 13 | |

3V3 is also on CN11 pin 16, 5V on CN11 pin 18, GND on CN11 pins 8/19/20/22.

---

## Spring encoders — 4 × AS5047P on SPI1

One shared bus. Every sensor sees the same SCK, MOSI and MISO; each has its own
chip select, and **exactly one is low at a time**.

| STM32 | Function | Zio header | ST morpho | Goes to |
|---|---|---|---|---|
| **PB3** | `SPI1_SCK` | CN7 pin 15 (**D23**) | CN12 pin 31 | CLK of all four |
| **PD7** | `SPI1_MOSI` | CN9 pin 2 (**D51**) | CN11 pin 45 | MOSI of all four |
| **PB4** | `SPI1_MISO` | CN7 pin 19 (**D25**) | CN12 pin 27 | MISO of all four |
| **PF1** | `enc_cs_l_hip` | CN9 pin 19 (**D69**) | — | CSn, **left hip** |
| **PD15** | `enc_cs_l_knee` | CN7 pin 18 (**D9**) | CN12 pin 48 | CSn, **left knee** |
| **PD14** | `enc_cs_r_hip` | CN7 pin 16 (**D10**) | CN12 pin 46 | CSn, **right hip** |
| **PF5** | `enc_cs_r_knee` | CN7 pin 20 (**D8**) | CN12 pin 36 | CSn, **right knee** |

6.25 MHz, SPI mode 1. `spring_angle[]` order is fixed by which pin a sensor's
CS is on: **0 left hip, 1 left knee, 2 right hip, 3 right knee**. If a spring is
reported as another one, a CS wire is on the wrong pin — `s_cs[]` in
`enc_as5047p.c` is the one place to change.

### On the AS5047P-TS_EK_AB adapter board

**All four run at 3.3 V since 2026-12-14**, powered from the Nucleo's **3V3**
(CN8 pin 7, or CN11 pin 16). They used to run at 5 V. Each AS5047P draws
about 12 mA, so the four together are about 50 mA of the U16 regulator's 1.3 A.
The rest of this section explains what 3.3 V mode means on the adapter, and
why the board must be *set* for it, not just fed it.

| Adapter pin | 5 V mode (factory default) | **3.3 V mode (fitted now)** |
|---|---|---|
| P1-1 `5V` | supply **input** | tied to the 3.3 V supply (VDD = VDD3V3) |
| P1-2 `3V3` | the internal LDO's **output** — leave unconnected | tied to the 3.3 V supply: the LDO is bypassed |
| P1-4 `CSn`, P1-5 `CLK`, P1-6 `MOSI`, P1-7 `MISO` | SPI | SPI |
| P1-8 `GND` | ground | ground |

**P1-2 is an output, not a rail.** The silkscreen says "3V3" and looks like a
supply input; it is the internal regulator's output, decoupled on-board by C2.
Wiring 5 V to it back-feeds the regulator and lifts the digital I/O to 5 V,
which PB4 is not guaranteed to survive.

Supply selection, from the adapter board manual: **5 V operation is R1
populated, R2 removed — the factory default.** 3.3 V operation is the reverse:
**R2 populated, R1 removed** (JP1 selects the same thing), which joins VDD to
VDD3V3 so the chip runs straight from the 3.3 V supply.

- **An adapter set for 3.3 V must never see 5 V.** With the regulator bypassed,
  5 V goes straight onto the chip and its I/O, and MISO then drives 5 V into
  PB4. Check that the setting matches the rail it's wired to before powering a
  replacement adapter.
- **An adapter still set for 5 V and fed 3.3 V** runs its LDO with almost no
  headroom. The chip may brown out, or read with a marginal supply. Same check.

MISO swings 0–3.3 V either way. Before connecting MISO to PB4 on a newly built
harness, measure: P1-2 to GND should read **~3.3 V**, and MISO idle should
never exceed it.

Magnet strength, as the sensor check reported it on 2026-12-14 at 3.3 V
(AGC: 0 = strong field, 255 = the chip's maximum gain, i.e. a weak field):
both **hips 255**, both **knees ~125**. The hips have no margin left. The right
hip read MAGL with garbage angles on 12-13, and was fine on 12-14 without
anything being changed. If a hip goes to 0% valid again, check its magnet gap
and centring (below) before the wiring.

### Magnet mounting — check this before blaming the firmware

From the adapter board manual §2.1, and the usual cause of an encoder that reads
nonsense while reporting no error at all:

- diametric magnet, **6 × 2.5 mm** (the AS5000-MD6H-2 in the kit)
- centred on the package to within **0.5 mm**
- airgap **0.5 mm to 3 mm**
- **the holder must not be ferromagnetic** — brass, aluminium, copper or
  stainless steel

A steel holder or a steel screw nearby warps the field, and the chip has no way
to know. Spin the magnet by hand: the angle should sweep smoothly through a full
turn, not jump or stick.

### Long leads

The encoders are a metre of wire from the board, running a 6.25 MHz bus. Put a
100 nF capacitor at each sensor's supply pin, at the connector on the leg, and
twist or screen SCK/MISO/MOSI. The driver counts parity failures and error flags
per sensor — watch `enc_valid` and the error counters before trusting the
springs.

---

## IMU — BNO085, SHTP over UART

| STM32 | Function | Zio header | ST morpho | Breakout pin |
|---|---|---|---|---|
| **PD5** | `USART2_TX` | CN9 pin 6 (**D53**) | — | **SCL** — the sensor's RX |
| **PD6** | `USART2_RX` | CN9 pin 4 (**D52**) | — | **SDA** — the sensor's TX |
| 3V3 | — | CN8 pin 7 | — | Vin |
| GND | — | CN8 pin 11 | — | GND |
| **PE3** | `IMU_RST` (open-drain, active low) | — | CN11 pin **47** | **RST** — *planned, not yet wired; see below* |

3 Mbaud, PCLK1 at 150 MHz, 0% baud error. Crossed as always: our TX to its RX.

**The breakout labels are misleading on purpose.** In UART mode the pin marked
`SCL` is the sensor's receive and `SDA` is its transmit — they are not I²C here.

**Mode straps: `PS1` → 3V3, `PS0` left alone.** That selects UART-SHTP. The
straps are sampled at the **sensor's** reset, so after changing them you must
fully power-cycle — `-rst` and the black button restart the STM32 but do not
drop the BNO085's 3.3 V.

### The reset line — PE3, CN11 pin 47 (planned 2026-12-14)

UART mode *runs* without a reset line, but it doesn't *start* reliably without
one. After a full power-up the sensor sometimes sends **nothing at all**.
Measured 2026-12-14 over SWD, the board running: 0 bytes received, the receiver
armed and healthy, the firmware's recovery firing every ~0.8 s. Each recovery
is a reset *command* sent over the UART, and a sensor that isn't listening on
the UART never gets it. A flash or the black button didn't clear it either
(the sensor keeps its power through those). A full power cycle sometimes did.
Pulling RST low clears it every time.

- **Wire:** the breakout's **RST** pin to **PE3, CN11 pin 47**. Nothing else:
  GND is already shared. PE3 was the left heel switch's input and has been
  unconnected since the feet went to one switch each (protocol v9). It sits
  next to PE2 (CN11 pin 46), the left foot switch.
- **Firmware:** `IMU_USE_RST_PIN` in `Appli/App/imu_bno085.c` is **still 0**.
  Set it to 1 with `IMU_RST_PORT` GPIOE / `IMU_RST_PIN` GPIO_PIN_3, as an
  **open-drain** output with pull-up: the STM32 only ever pulls RST low and
  never drives it high against the breakout's own pull-up. The existing code
  then holds it low for 10 ms at every start-up and every recovery.
- **Not PA8.** The firmware comment that once suggested it predates finding
  out what PA8 carries on this board (below).

### Not PA9/PA10

The IMU used to be on USART1 at PA9/PA10. It was moved because **PA9 is not a
free pin**: UM3276 Table 9 has it carrying `I2C_SDA` to the TCPP03-M20 USB-C
controller through solder bridge **SB35, closed by default**. **PA8** is the
matching `I2C_SCL` through **SB31** — so it is also a poor choice for anything,
including the IMU reset line that `imu_bno085.c` once suggested for it.

### First thing to check after soldering

Run `NEXUS_MODE_IMU` and look at the first bytes received:

| bytes | meaning |
|---|---|
| `7E 01 …` | correct — SHTP framing, baud right |
| `AA AA …` | the sensor is in **UART-RVC** mode — fix PS1/PS0 |
| noise | **baud mismatch** — nothing downstream will ever parse |

---

## CAN — 2 × FDCAN to the ODrive S1 drives

| STM32 | Function | Zio header | ST morpho | Bus |
|---|---|---|---|---|
| **PD1** | `FDCAN1_TX` | CN9 pin 27 (**D66**) | CN11 pin 55 | **bus 0 — left leg** |
| **PB8** | `FDCAN1_RX` | CN7 pin 2 (**D15**) | CN12 pin 3 | bus 0 — left leg |
| **PB6** | `FDCAN2_TX` | — | **CN12 pin 17** | **bus 1 — right leg** |
| **PB5** | `FDCAN2_RX` | CN7 pin 14 (**D11**) | CN12 pin 29 | bus 1 — right leg |

**FD with BRS: 1 Mbit arbitration / 2.5 Mbit data**, sample point 87.5% on both
phases to match the ODrive S1. Every drive must be set to the same — one left at
another rate, or in classic mode, is electrically fine and completely silent.

**PB6 is only on the ST morpho header**, which is not fitted from the factory —
it is the one signal here that needs CN12 populated.

### Node IDs — set these in odrivetool

Joint index is **`bus * 4 + (node - 1)`**. Node IDs repeat per bus: each bus has
its own nodes 1–4, so both legs use the same four numbers.

| Bus | Node | Joint | Packet index |
|---|---|---|---|
| **0** — FDCAN1, PD1/PB8 | **1** | left hip pitch | 0 |
| 0 | **2** | left hip roll | 1 |
| 0 | **3** | left knee pitch | 2 |
| 0 | **4** | left ankle pitch | 3 |
| **1** — FDCAN2, PB6/PB5 | **1** | right hip pitch | 4 |
| 1 | **2** | right hip roll | 5 |
| 1 | **3** | right knee pitch | 6 |
| 1 | **4** | right ankle pitch | 7 |

Node 5 on each bus was the waist and is neither commanded nor expected. The RX
filter still accepts it, so an ODrive left at node 5 shows up in the `unknown`
counter rather than vanishing.

The ODrive arbitration ID is `node_id << 5 | cmd_id`, so node 1 occupies
0x020–0x03F, node 2 0x040–0x05F, and so on.

### Isolated transceivers (ISO1042B)

The ISO1042B has **two supply domains**, and they must stay separate or the
isolation does nothing:

| Transceiver pin | Supply |
|---|---|
| `VCC1`, `GND1` | the STM32's **3V3** and GND — logic side, so TXD/RXD come out at 3.3 V |
| `VCC2`, `GND2` | an **isolated 5 V**, referenced to the **CAN bus** ground |

Powering `VCC2` from the Nucleo's 5 V and tying `GND2` to the Nucleo's ground
shorts across the barrier. The part still works, as a very expensive
non-isolated transceiver — and the ground shifts from motor current, which are
exactly what the isolation is there to block, go straight into the MCU.

The firmware's transmitter delay compensation is tuned for the ISO1042's 152 ns
loop delay. Fitting a non-isolated part instead means retuning the SSP offset.

Each end of the bus needs **120 Ω** termination, and only the two ends.

---

## Foot switches

| STM32 | Label | ST morpho | Goes to |
|---|---|---|---|
| **PE2** | `L_TOE` | CN11 pin 46 | the **left** foot's switch |
| **PE4** | `R_TOE` | CN11 pin 48 | the **right** foot's switch |
| PE3 | `L_HEEL` | CN11 pin 47 | the **IMU's RST** (planned, see the IMU section) — no longer a foot input |
| PE5 | `R_HEEL` | CN11 pin 50 | **unconnected** |

One switch per foot now, at the centre of the sole. The pin names are CubeMX's
and date from when each foot had a toe and a heel switch; renaming them needs
the `.ioc` opened in the GUI, so the mapping is written out in `contact_init()`
instead.

Switches are wired to **GND** with the STM32's internal pull-ups, so a closed
switch reads 0.

### Wiring each switch

Two wires per switch: one to the foot's input pin, one to ground. A plain
switch has no polarity, so either wire can go to either point.

| Switch | Wire 1 | Wire 2 |
|---|---|---|
| **Left foot** | **PE2**, CN11 pin 46 | **GND**, e.g. CN11 pin 8, 19, 20 or 22 |
| **Right foot** | **PE4**, CN11 pin 48 | **GND**, the same or another GND pin |

- **Never connect a switch to 3V3 or 5V.** The pull-up is inside the STM32. A
  pressed switch pulls the pin to ground, and that is what reads as contact.
- **A three-terminal microswitch (COM / NO / NC):** use **COM and NO**, so the
  circuit closes when the foot is loaded. NC inverts it: the robot would think
  the foot is down whenever it is in the air.
- Leave PE5 (CN11 pin 50) unconnected. PE3 (CN11 pin 47) is reserved for the
  IMU's reset line.

### Long wires down the leg

The wires run the length of each leg, alongside the motor cables, and the
internal pull-up is weak (about 40 kΩ). Contact timing is what the estimator
trusts most, so a flicker here becomes a velocity error.

- **Twist each switch's two wires together** all the way down the leg.
- If contact flickers with the motors powered, put **100 nF across the switch**
  (signal to GND), at the board end.
- Optionally, add a **4.7 kΩ pull-up from each signal pin to 3V3** to make the
  line much stiffer against pickup.

**To check:** `zeus check` lists each foot switch. Press each one and watch it
change.

---

## Everything else, so it is not accidentally reused

| STM32 | Used by |
|---|---|
| PA13, PA14 | SWD — the debugger. Do not touch. |
| PD8, PD9 | USART3, the ST-LINK virtual COM port (the console) |
| PM5, PM6 | USB high speed to the Pi — the data link |
| PN0–PN11 | XSPI2, the external flash the Appli executes from |
| PH0, PH1 | the 24 MHz crystal |
| PD10, PD13, PB7 | LD1 green, LD2 yellow, LD3 red |
| PC13 | the blue USER button |
| PA8, PA9 | `I2C_SCL`/`I2C_SDA` to the TCPP03-M20 via SB31/SB35 — **not free** |

---

## Grounding, once motor power is live

The Pi and the board on separate supplies are bonded through the USB cable.
Keep both on one power strip. Once the drives are energised, the ground offsets
stop being millivolts: put a **USB isolator** between the Pi and the board.

Note that the link currently enumerates at **high speed (480 Mbit)** and most
cheap isolators are full speed only — check the part before buying.
