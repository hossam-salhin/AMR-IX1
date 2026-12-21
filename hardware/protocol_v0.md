# AMR-IX1 Pi <-> ESP32 Serial Protocol — v0 PROPOSAL

> **Status:** **PROPOSAL (v0)** — not yet confirmed by the hardware teammate.
> **Scope:** Covers **only** the USB-serial link between the Raspberry Pi 5 and the ESP32.
> The **ESP32 <-> hoverboard motor board** link is owned by the hardware teammate's firmware and is **not** redesigned here.

---

## 1. Link & Framing

* **Port (Linux udev symlink):** `/dev/esp32` (placeholder until udev rule is added)
* **Serial settings:** `115200` baud, `8N1`, binary, **little-endian**
* **Max payload size:** `64` bytes

| Field | Size | Type | Description |
| :--- | :---: | :---: | :--- |
| `SOF` | 2 B | `uint8[2]` | Start bytes: `0xAA 0x55` |
| `LEN` | 1 B | `uint8` | Length of `PAYLOAD` in bytes (`0..64`) |
| `TYPE` | 1 B | `uint8` | Message type ID |
| `SEQ` | 1 B | `uint8` | Rolling sequence number (`0..255`) |
| `PAYLOAD` | `LEN` B | bytes | Little-endian struct |
| `CRC16` | 2 B | `uint16` | CRC-16/CCITT-FALSE over `[LEN, TYPE, SEQ, PAYLOAD...]` |

* **CRC-16/CCITT-FALSE:** poly `0x1021`, init `0xFFFF`, refin `false`, refout `false`, xorout `0x0000`.
* **Resync rule:** Drop bytes until `0xAA 0x55` is seen; reject frames with `LEN > 64` or CRC mismatch and increment error counter.

---

## 2. Mandatory ESP32 Safety Rules

1. **Disabled at boot:** All 4 drive motors start **DISABLED** after power-on or reset. The ESP32 ignores `DRIVE_CMD` until an explicit `ENABLE(motors=1)` command arrives **and** hardware E-stop is clear.
2. **250 ms command/heartbeat watchdog:** If no valid `DRIVE_CMD` or `HEARTBEAT` arrives for **250 ms**, the ESP32 immediately sets all motor speeds to **0** (and reports `FAULT_WATCHDOG`).
3. **Hardware E-stop overrides software:** Reading the physical E-stop input as active forces motor commands to **0**, disables motors, and sets `FLAG_ESTOP_ACTIVE`. Releasing E-stop does **not** auto-re-enable motors.
4. **Reconnect does not auto-enable:** Software reconnects always start in disabled state and wait for an explicit enable.

---

## 3. Message Types (v0)

### 3.1 `0x01` `HELLO_REQ` (Pi -> ESP32) / `0x81` `HELLO_RESP` (ESP32 -> Pi)
* **`HELLO_REQ`:** `LEN = 0` (empty payload).
* **`HELLO_RESP` (8 B):**
  * `proto_major` (`uint8`) — `0`
  * `proto_minor` (`uint8`) — `1`
  * `fw_major` (`uint8`), `fw_minor` (`uint8`), `fw_patch` (`uint8`)
  * `capabilities` (`uint8` bitmask): bit0 = `arm_pos_feedback`, bit1 = `gas_ppm`, bit2 = `temps`
  * `reserved` (`uint16`)

### 3.2 `0x02` `ENABLE_CMD` (Pi -> ESP32, 2 B)
* `motors_enable` (`uint8`): `0` = disable, `1` = enable
* `arm_enable` (`uint8`): `0` = disable/hold, `1` = enable

### 3.3 `0x03` `DRIVE_CMD` (Pi -> ESP32, 8 B)
Wheel order matches URDF / `naming.md`: `[F_L, B_L, F_R, B_R]`.
* `wheel_vel_rad_s[4]` (`int16[4]`): target angular velocity in **`0.01 rad/s`** units (`+` = forward motion for all 4 wheels; ESP32 handles any reversed motor polarity).

### 3.4 `0x04` `ARM_CMD` (Pi -> ESP32, 16 B)
Joint order: `[shoulder_joint, elbow_joint, cam_stand_joint, cam_box_joint]`.
* `pos_rad[4]` (`int16[4]`): target angle in **`0.001 rad`** units.
* `max_speed[4]` (`uint16[4]`): per-joint speed limit in **`0.001 rad/s`** units (`0` = firmware safe default).

### 3.5 `0x05` `HEARTBEAT` (Both ways, 10 Hz, 4 B)
* `uptime_ms` (`uint32`): sender monotonic uptime in ms.

### 3.6 `0x82` `DRIVE_FB` (ESP32 -> Pi, 20 Hz, 16 B)
* `wheel_pos_rad[4]` (`int16[4]` or `int32[4]` — **v0 uses `int16[4]` wrapped, or `int32[4]`? Proposed: `int32[4]`**, wait: `4 * 4 = 16 B` for pos + `4 * 2 = 8 B` for vel = `24 B`).
Let's keep `DRIVE_FB` **24 B** so position never wraps:
  * `wheel_pos_rad[4]` (`int32[4]`): cumulative position in **`0.001 rad`** units
  * `wheel_vel_rad_s[4]` (`int16[4]`): measured velocity in **`0.01 rad/s`** units

### 3.7 `0x83` `ARM_FB` (ESP32 -> Pi, 10 Hz, 17 B)
* `pos_rad[4]` (`int16[4]`): joint position in **`0.001 rad`** units
* `vel_rad_s[4]` (`int16[4]`): joint velocity in **`0.001 rad/s`** units
* `flags` (`uint8`): bit0 = `ARM_ESTIMATED` (`1` if no position sensor; ESP32 echoes ramped command), bit1 = `ARM_MOVING`

### 3.8 `0x84` `SENSORS_FB` (ESP32 -> Pi, 2 Hz, 15 B)
* `gas_raw` (`uint16`): raw ADC reading
* `gas_ppm` (`uint16`): calibrated CH4 in **`0.1 ppm`** units (`0xFFFF` if uncalibrated)
* `gas_warmup` (`uint8`): `1` = sensor still warming up, `0` = ready
* `battery_mv` (`uint16`): pack voltage in **`mV`**
* `battery_ma` (`int16`): pack current in **`10 mA`** units (`+` discharge, `-` charge)
* `temp_board_f_dc` (`int16`): front motor board temp in **`0.1 °C`**
* `temp_board_r_dc` (`int16`): rear motor board temp in **`0.1 °C`**
* `temp_esp_dc` (`int16`): ESP32/box temp in **`0.1 °C`**

### 3.9 `0x85` `STATUS_FAULTS` (ESP32 -> Pi, 2 Hz & on change, 6 B)
* `motors_enabled` (`uint8`): `0`/`1`
* `estop_active` (`uint8`): `0`/`1` (physical E-stop button state)
* `fault_mask` (`uint32` bitmask):
  * bit0 (`0x0001`): `FAULT_WATCHDOG`
  * bit1 (`0x0002`): `FAULT_ESTOP_ACTIVE`
  * bit2 (`0x0004`): `FAULT_FRONT_BOARD_COMM`
  * bit3 (`0x0008`): `FAULT_REAR_BOARD_COMM`
  * bit4 (`0x0010`): `FAULT_UNDERVOLTAGE`
  * bit5 (`0x0020`): `FAULT_OVERTEMP`
  * bit6 (`0x0040`): `FAULT_CRC_ERROR`
  * bit7 (`0x0080`): `FAULT_BAD_STATE`
