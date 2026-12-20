# Technical details

This covers how the Bluetooth link and calibration actually work — useful for debugging,
porting, or understanding the log output at `DEBUG`/`VERBOSE`. For normal use, see
[README.md](README.md).

## Zeroing

The board keeps three calibration points per load cell — 0 kg, 17 kg and 34 kg — plus a
reference temperature, in its own EEPROM. A reading is produced by interpolating each
cell between those points and correcting for the difference between the current
temperature and the reference temperature.

The 0 kg point drifts (hysteresis after unloading, and with time since power-on), so
Nintendo's manual requires setting the zero point before every measurement. This
component does that at the start of each connection, in host RAM only (manual section
3.5); the board's EEPROM calibration is never written:

1. The board's 0/17/34 kg points and reference temperature are read from EEPROM.
2. The reporting mode is set to `0x34`, which is what makes the board stream weight
   reports. The first 200 ms of reports are discarded (values fluctuate briefly after
   a reporting change, manual section 3.5).
3. The raw sensors are averaged over 2 seconds (120 samples at 60 Hz) with nothing on
   the board.
4. The factory calibration points are shifted in RAM by (average − factory 0 kg point)
   per sensor, spans unchanged. Subsequent readings interpolate against the shifted
   points, so they measure change in counts from the empty-board average — including
   when the empty-board counts sit below the factory 0 kg points, which the clamped
   factory conversion alone would lose.

A reading therefore comes from the board's factory calibration — including the factory
reference temperature used for temperature correction — minus the zero point measured
moments before stepping on.

Zeroing runs before you step on, because it needs an empty board and a measurement needs
you on it. `Ready to weigh` goes on once the zero point is set, and only then is a
weight measured.

The average is discarded and retried, up to three times, if a sensor moved more than 200
counts over the window or the board already reads over 5 kg. If no usable average is
found, `Ready to weigh` stays off and no weight is published for that session.

Because the EEPROM is never written, the factory calibration block — including the
checksum at `0xA4003C` — remains intact and valid for other hosts such as Wii Fit. The
whole factory block is logged at `DEBUG` on every connection.

## Measurement

Stepping on takes a second or two: one foot first, load ramping and shifting between
cells. The board reports continuously during weighing. The component waits until both
the left and right sensor pairs carry load steadily (60 reports), then collects 120
reports (about 2 seconds at 60 reports per second). The
window is accepted only if its minimum and maximum are within ±0.3 kg of the mean
(manual section 4.4); otherwise the component settles and collects a new window. The
temperature correction (Wii Fit's formula, see WiiBrew) is applied once to the window
average, using the window's average temperature against the factory reference
temperature. The per-board offset is applied after that.

## Pairing internals

A stored link key is what marks a board as paired, and only a board with one is allowed
to connect. The board pages the ESP32, the ESP32 checks its NVS for a key for that
address, and the connection is refused if there isn't one.

Link keys are persisted in NVS (`lk<MAC-reversed>` keys in the `wii_bb` namespace), so a
later reconnect re-authenticates from the stored key.

Answering a PIN request is what performs pairing, so a PIN request is only answered
inside the pairing window opened by **Start sync**. That button allows an unpaired board
to connect and complete PIN entry for 60 seconds, then runs an inquiry to find it. Both
removal buttons disconnect a connected board immediately rather than leaving the session
up until it times out.

## Reconnection protocol

The RVL-WBC-01 pages the previously paired host whenever it is stepped on. The Bluetooth
baseband pager becomes the link's initial master, but the board's firmware only proceeds
to authentication and L2CAP once the *host* has taken the master role. Two things make
that happen on an ESP32:

1. **The btdm controller must be built for BR/EDR.** ESPHome's default sdkconfig leaves
   the controller at `BTDM_CTRL_MODE_BLE_ONLY` (with `BR_EDR_MAX_ACL_CONN_EFF=0`) even
   when `CONFIG_CLASSIC_BT_ENABLED` is set, because arduino-esp32's `btStart()` enables
   classic at runtime regardless. In that configuration the accept-time role switch fails
   (`Role Changed status=0x35`) and classic links behave erratically. The sample
   configuration sets `CONFIG_BTDM_CTRL_MODE_BR_EDR_ONLY`, which compiles the controller
   for classic-only use and fixes the role switch.
2. **The host must become master and defer auth.** The component accepts the board's
   page with `role=0x00`, sends `Write_Default_Link_Policy_Settings(0x0001)` during init
   so the controller is permitted to switch roles, and issues an explicit `Switch_Role`
   after the link is established. `Authentication_Requested` is deferred until the
   `Role Changed` event resolves. Once the host is master and the link is encrypted, the
   *board* opens L2CAP PSM `0x11`/`0x13`, so on a reconnect the host waits for the
   channels instead of initiating them.

If the board fires a role switch of its own at the same instant as ours, the two LMP
transactions collide and we end up slave anyway, which strands the session. That
collision is detected, and the role switch is retried once the link is encrypted and the
board's own attempt has long finished, which cannot collide again.

The board also re-pages within a few seconds of a clean disconnect while someone is still
standing on it. Those pages are rejected for 10 seconds after each attempt, which stops
the board from immediately re-connecting before it has been stepped off.

## Contributions

- The original wiimote code (wiimote_bt.h, Wiimote.h and Wiimot.cpp) was from https://github.com/takeru/Wiimote, and was extended in https://github.com/gulrotkake/esp32_wiimote .
- Zeroing follows the procedure in Nintendo's own balance board programming manual and the register map in [WiiBrew](https://wiibrew.org/wiki/Wii_Balance_Board).
