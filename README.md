# VL53L5CX Point Cloud Scanner

A handheld 3D scanner built from a VL53L5CX time-of-flight array and an IMU, read straight from the browser over Web Serial. The ESP32 streams newline-delimited JSON; a single HTML file turns it into a live point cloud, fits planes to it, and accumulates it into a world-space map.

No Python, no local server, no build step. Open the page, pick a port, done.

---

## What's in here

| File | What it is |
|---|---|
| `index.html` | The viewer. Three.js point cloud, zone matrix, plane fitting, mapping, device controls. Self-contained. |
| `vl53l5cx_reader.ino` | ESP32 firmware for the **BNO08x** IMU. |
| `vl53l5cx_mpu6050_reader.ino` | ESP32 firmware for the **MPU6050** IMU. |

Flash **one** of the two firmware files. Both speak the identical line protocol, so `index.html` works with either without modification. Nothing in the viewer knows or cares which IMU is on the other end of the cable.

---

## Which firmware should I use?

**BNO08x** if you have one. It has a dedicated fusion processor, calibrates itself continuously, and its yaw holds still for long stretches. Better for world-space mapping, where drift smears the accumulated cloud.

**MPU6050** if that's what's in the drawer. It reports raw accelerometer and gyroscope counts, so orientation is computed on the ESP32 with a Madgwick filter. Live viewing looks fine. Yaw drifts faster, so you'll reach for the Tare button more often, and long mapping runs will smear.

---

## Hardware

### Bill of materials

- ESP32 development board (classic ESP32, e.g. DevKitC)
- VL53L5CX 8×8 time-of-flight breakout (SparkFun or ST)
- One of: BNO08x breakout, or MPU6050 breakout
- USB cable that carries data, not just power

### Wiring — BNO08x build

Both sensors share one I2C bus. The BNO08x is comfortable at the speed the ToF sensor needs.

| Signal | VL53L5CX | BNO08x | ESP32 |
|---|---|---|---|
| Power | VIN | VIN | 3V3 |
| Ground | GND | GND | GND |
| I2C data | SDA | SDA | **GPIO 4** |
| I2C clock | SCL | SCL | **GPIO 5** |
| ToF enable | LPn | — | **GPIO 19** |

Addresses: VL53L5CX at `0x29`, BNO08x at `0x4A` (the firmware also tries `0x4B`).

### Wiring — MPU6050 build

Two separate I2C buses. See [Why two buses](#why-two-buses) below.

| Signal | VL53L5CX | ESP32 |
|---|---|---|
| Power | VIN | 3V3 |
| Ground | GND | GND |
| I2C data | SDA | **GPIO 4** |
| I2C clock | SCL | **GPIO 5** |
| ToF enable | LPn | **GPIO 19** |

| Signal | MPU6050 | ESP32 |
|---|---|---|
| Power | VCC | 3V3 |
| Ground | GND | GND |
| I2C data | SDA | **GPIO 32** | feel free to use your own pins like 21 22 etc |
| I2C clock | SCL | **GPIO 33** |
| Address select | AD0 | GND |
| Interrupt | INT | *not connected* |

Addresses: VL53L5CX at `0x29` on bus 0, MPU6050 at `0x68` on bus 1. Tie `AD0` high for `0x69` and change `MPU_ADDR` in the firmware to match.

### Pull-up resistors

Both buses need pull-ups to 3V3. Nearly every breakout has them fitted already, so in practice you don't add anything. The one case that bites people — two boards on the same bus doubling up the pull-ups — doesn't arise in the MPU6050 build, since each device gets its own bus.

### If GPIO 32 and 33 aren't free

Nothing is special about 32 and 33. They were picked because they're plain GPIOs on the classic ESP32 with no boot-time duties. Any two free pins work — change `SDA_IMU` and `SCL_IMU` at the top of `vl53l5cx_mpu6050_reader.ino` and rewire.

Good alternatives: **13, 14, 16, 17, 18, 23, 25, 26, 27**.

Pins to avoid on the classic ESP32:

- **6–11** — wired to the SPI flash chip. Using them will brick the boot.
- **34–39** — input only. They physically cannot drive SDA or SCL.
- **0, 2, 12, 15** — strapping pins, read at reset to decide boot mode. A sensor's pull-up on one of these can stop the board booting.
- **1, 3** — UART0 TX/RX, which is the USB serial connection this whole project runs on.

On an ESP32-S3 or C3 the safe set is different; check your board's pinout before picking.

### A note on GPIO 4 and 5

The original firmware's header comment says SDA on GPIO 21 and SCL on 22, but the `#define`s say 4 and 5. Both files here use **4 and 5**, since that's what actually compiles and runs. If your board is wired to 21/22, change `SDA_TOF` and `SCL_TOF`.

### Why two buses

The VL53L5CX result read is over a kilobyte per frame. At 1 MHz that costs roughly 10 ms. The MPU6050 is only rated to 400 kHz, so sharing a bus means dropping the whole bus to 400 kHz — which pushes that read past 30 ms, eating most of the 66 ms frame budget at 15 Hz.

Giving the MPU6050 its own bus costs two GPIOs and makes the problem disappear. The ToF sensor keeps its 1 MHz bus; the IMU gets a 400 kHz one. The BNO08x build doesn't need this because it runs happily at 1 MHz alongside the ToF sensor.

---

## Firmware setup

### Arduino IDE libraries

Both builds need:

- **SparkFun VL53L5CX Arduino Library**

The BNO08x build additionally needs:

- **SparkFun BNO08x Arduino Library**

The MPU6050 build needs **nothing else**. The IMU is driven through raw register reads — six registers and a `WHO_AM_I` — which avoids the version pinning and ESP32-core breakage that the popular MPU6050 libraries are prone to.

### Flashing

1. Select your ESP32 board in Tools → Board.
2. Open the `.ino` for your IMU and upload.
3. **Close the serial monitor.** Only one program can hold the port, and the viewer needs it.

The firmware runs at **921600 baud**. An 8×8 frame is around 700 bytes of JSON; at 15 Hz that's ~105 kbps of payload, which does not fit inside 115200 baud once start and stop bits are counted. At the old rate the TX buffer silently backs up and the browser sees latency that grows without bound.

---

## Running the viewer

Web Serial only works on **Chrome, Edge or Opera on desktop**, and only on a secure origin.

Serve the folder:

```bash
python3 -m http.server 8000
```

then open `http://localhost:8000`. `localhost` counts as secure, so this is enough — you don't need HTTPS.

Opening `index.html` directly from a `file://` path sometimes works and sometimes silently does nothing when you click the port picker. If that happens, use the command above.

Click **Choose port and connect**, pick your board's port, and the viewer asks the board to identify itself. If you picked the wrong port or the wrong baud rate, you find out in about three seconds instead of staring at an empty scene.

**Open viewer without a board** feeds it synthetic data — a tilted wall about 60 cm away with a bump wandering across it. Useful for checking the rendering side without hardware plugged in.

---

## Viewer controls

**Zone matrix** — the raw 8×8 grid drawn as itself, blue near to red far, crosshatched where the sensor didn't trust the reading. The white square marks zone 0 so the array's orientation is never ambiguous.

**Coordinate method** — *Uniform grid* treats the array as an ideal pinhole with equal angular steps. *ST lookup table* uses ST's per-zone calibrated pitch and yaw values, which account for the real lens optics being non-uniform across the array. ST is more accurate and 8×8 only.

**Temporal filter** — exponential moving average over the distance array. Trades latency for a steadier cloud.

**Plane fit** — least squares or RANSAC, fitted in sensor-local coordinates so the plane rides with the sensor. RMSE is reported in the section header, which makes it a decent flatness check.

**Mapping** — accumulates points in world space using the IMU orientation at capture time, with voxel decimation and a point budget. Needs a working IMU; without one every frame lands in the same place.

**Device** — resolution and rate are sent to the board live. 8×8 tops out at 15 Hz, 4×4 runs to 60 Hz.

Press `R` or click **Reset camera** to get back to the default view. Orbit with left drag, pan with right drag or shift-drag, zoom with the wheel.

---

## MPU6050: two things you'll need to do

### Gyro bias calibration

The MPU6050 doesn't calibrate itself. At boot the firmware averages 500 samples to measure the gyro's zero offset, which takes about a second — **leave the board sitting still through it**. If it detects motion it says so in the device log and carries on with zero bias, which means yaw creeps steadily until you recalibrate.

To recalibrate later, send `c`. There's no button for this in the viewer, so you'd disconnect and use a serial monitor.

### Axis remapping

The viewer assumes the IMU's axes line up with the IMU board's frame, and applies its own fixed 90° yaw correction to reach the ToF sensor's frame. Whether that holds for your MPU6050 depends on how you physically mounted it.

`remapAxes()` in the firmware is identity by default. To find your mapping, send `d` — it dumps one raw accelerometer and gyroscope reading into the viewer's device log. Three readings tell you everything:

- **Level**: Z should read near +1 g (about +8192 counts).
- **Nose up**: X should go negative.
- **Rolled right**: Y should go negative.

Swap or negate axes in `remapAxes()` until it does. The function is called on both the accelerometer and gyroscope vectors, so one edit fixes both.

---

## Wire protocol

The board emits one JSON object per line. Frames look like:

```json
{"v":"0.2.0","seq":1042,"t":68350,"res":8,"hz":15,
 "distances":[...64 ints, mm...],
 "status":[...64 ints...],
 "quat":[w,x,y,z]}
```

Status `5` means a valid reading; anything else is drawn grey and excluded from plane fits and mapping. `quat` is omitted entirely when no IMU was found.

Commands are single lines, one per `\n`:

| Command | Effect |
|---|---|
| `?` | Identify — replies with firmware version, resolution, rate, which sensors were found |
| `s1` / `s0` | Start / stop streaming |
| `r4` / `r8` | Set resolution (rate is clamped to fit) |
| `f<hz>` | Set ranging frequency, e.g. `f15` |
| `t` | Tare — current orientation becomes the new zero |
| `T` | Clear the tare |
| `x1` / `x0` | Include / exclude per-zone reflectance |
| `c` | Recalibrate gyro bias *(MPU6050 only)* |
| `d` | Dump raw accel/gyro to the log *(MPU6050 only)* |
| `R` | Reboot |

Both firmwares report version `0.2.0`, which matches the `VERSION` constant in `index.html`. The viewer warns in its log if they diverge. If you fork the protocol, bump both.

---

## Troubleshooting

**Port picker does nothing.** You're probably on `file://`. Serve the folder over `localhost`.

**"Connected, but the board is not answering."** Wrong port, wrong baud, or a serial monitor still holding the connection. The baud dropdown must read 921600 unless you changed `SERIAL_BAUD`.

**`sensor_init_failed` in the log.** LPn isn't high, or the ToF sensor's SDA/SCL are on different pins than the firmware thinks. The board keeps running and reports the error rather than trapping, so the log is the place to look.

**`imu_not_found`.** Check `AD0` — if it's floating the address is undefined. Confirm the IMU is on bus 1 pins, not accidentally wired alongside the ToF sensor.

**Point cloud rotates the wrong way, or tilts when you yaw.** Axis remapping. See above.

**Cloud drifts sideways during mapping.** Gyro bias. Recalibrate with `c` while holding the board still, then clear the map and start over.

**`sensor.begin(TOF_ADDR, Wire)` won't compile.** Older SparkFun library versions lack that overload. Use plain `sensor.begin()` — `Wire` is already bound to the right pins by that point, so behaviour is identical.

**Frames dropping.** The viewer counts them in the Dropped readout. If it climbs steadily at 8×8, something else is contending for the USB serial port or the browser tab is throttled in the background.

---

## Coordinate conventions

Z is up. The sensor looks along +Z. The VL53L5CX reports **perpendicular** distance, not radial — the ST lookup path converts to a hypotenuse before projecting, the uniform path doesn't need to.

The lens inverts the image, so both axes are flipped about the array centre. If your point cloud is mirrored, that's the line to look at.
