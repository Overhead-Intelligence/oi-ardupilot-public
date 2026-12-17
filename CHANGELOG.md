# Changelog

Overhead Intelligence's ArduPilot firmware. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

These version numbers are this fork's own and are independent of ArduPilot's. Every release
names the upstream ArduPilot release it is built on, and the firmware reports both: the banner
and the dataflash log read `OI-1.0.0 (abcd1234) [ArduPlane V4.7.2]`.

## [Unreleased]

## [1.2.0] - 2026-12-17

### Added

- Releases include `OI-Airspeed` firmware for the AUAV-L10D node as `.apj` and `.bin` files. The peripheral manifest points to the raw binary. The application defaults to `ARSPD_TYPE=17` and `CAN_BAUDRATE=500000`. Other AP_Periph boards still default to 1 Mbit/s unless they override the first port's rate.

### Fixed

- The AUAV barometer now polls every 50 ms instead of 40 ms to give the sensor more time to finish a conversion. This backports ArduPilot/ardupilot#34588. For a DroneCAN sensor, update the node itself.

### Notes

- **Check the physical board before migrating.** OI nodes running `MatekL431-AUAV` share board ID 1062 and the same node name with genuine Matek hardware. Select the OI image manually only for a confirmed OI board. It has no MSP and its default would report one third of the differential pressure on a 30 inH2O sensor.
- **A fixed 500 kbit/s bus cannot complete a CAN update or recover a bad image.** The stock MatekL431 bootloader runs at 1 Mbit/s even when the application requests an update. Use an isolated bench bus with the application and updater at 1 Mbit/s, or use SWD. For a bad image, the bootloader alone needs the 1 Mbit/s bench bus.
- Verify both settings after migration. Stored values survive, including a saved 1 Mbit/s bench rate. Selecting an unchanged default over DroneCAN does not save it. A node with no stored rate will switch to 500 kbit/s when the OI application starts.

## [1.1.0] - 2026-12-10

### Added

- **CAMn_COMPID sets the MAVLink component ID a MAVLinkCamV2 camera is found at.** 0 keeps the old 100 plus the camera slot; 7 to 255 uses that ID, so camera slot 1 can drive a camera at component 101. Backported from upstream ArduPilot (ArduPilot/ardupilot#34276)
- **Every release now also carries the locked Remote ID build**, `arduplane-ODID-L-CubeOrangePlus-<tag>.apj`, built for the `CubeOrangePlus-ODID` board from the same commit as the open build. It has Remote ID compiled in and `DID_ENABLE` and `DID_OPTIONS` read-only, and it loads only on a Cube Orange+ that already carries the ODID bootloader. The open build, `arduplane-CubeOrangePlus-<tag>.apj`, is unchanged.
- The release build checks that each image carries its board's id.
- **TERRAIN_OPTIONS bit 3 and TERRAIN_OFS_FIX set a fixed terrain reference offset for a site.** With the bit set, the offset applied to terrain data from arming is TERRAIN_OFS_FIX, limited by TERRAIN_OFS_MAX, instead of the height difference measured at arming. For aircraft whose altitude comes from GPS, where the measured offset carries one GPS height reading into the whole flight. Off by default
- **The height difference at arming is reported and logged on every arming, also with TERRAIN_OFS_MAX at 0.** The message `Terrain: offset X m, arming sample Y m` and a new TOFS log record hold the sample, the applied offset, TERRAIN_OFS_MAX and whether the fixed offset was used. A warning is sent when the sample and the applied offset are more than 6 m apart

### Changed

- **`Tools/bootloaders/CubeOrangePlus-ODID_bl.bin` is replaced with a rebuild that reports the ODID board id (11063).** The copy inherited from upstream reports the open board's id (1063), see [ArduPilot/ardupilot#33897](https://github.com/ArduPilot/ardupilot/pull/33897): it does not lock a board, and a locked board whose bootloader was updated to it would stop booting the locked firmware. Git blob `fd6fa438ce` is replaced by `e21718f835`; the release build pins the new file by SHA-256.

### Fixed

- **Replay corrupted its own IMU data when given a Cube Orange Plus log.** The board logs replay records for 5 IMU instances, a default SITL build of Replay has room for 3, and the extra records were stored past the end of its arrays. Replay now skips records for instances it was not built for and says so once. Ground tool only; no change to vehicle firmware.

### Notes

- **Three upstream fixes for CI failures this version inherited from ArduPilot 4.7.** None changes how an aircraft flies; they were fixed on upstream master and never backported to 4.7.
  - The Plane `WatchdogHome` test failed about one run in three: the simulator's watchdog file could be left empty by the simulated reset, so home was not restored. It is now written to a temporary file and renamed into place (SITL only; ArduPilot/ardupilot#33710).
  - The SITL build occasionally failed with `ar: ... file truncated`: two libraries compiled the same generated DroneCAN file at once. The generated DroneCAN sources are now compiled once into a shared target (ArduPilot/ardupilot#33354). This changes how CAN-enabled boards, the Cube Orange Plus included, are built, not what the code does.
  - The Copter notch and FFT tests (and QuadPlane's equivalent) measured noise during the climb-out and often needed retries. They now wait for a stable hover first (ArduPilot/ardupilot#33506). Upstream notes this reduces the failures rather than removing them.
- **Upstream's branch-conventions check no longer runs on this fork's pull requests.** Its `check-merge-commits` job failed on every pull request here before checking anything (git refused the checkout in its container as "dubious ownership"), and its rules do not fit this fork's commit and release conventions. Upstream ArduPilot has run it only in its own repository since April 2026
- A board running the locked build will not arm without a working Remote ID module and a ground station supplying the aircraft ID and the operator's location, and neither setting can be turned off from a ground station. Use the open build for an aircraft that must stay unlocked.
- The locked build ships as the `.apj` only. There is no with-bootloader image for it: the ODID bootloader is installed separately, once, on a board that has been identified as a Cube Orange+.
- The open image is rebuilt for this release like any other; nothing in it changes because of the locked build.
- **The locked build's file name leads with `ODID-L-`, so a release lists it after the open build.** GitHub lists a release's files by name, and a ground station that takes the first `.apj` containing `CubeOrangePlus` (rather than matching the whole name) therefore keeps getting the open image. The release build fails if the locked image would ever list first.

## [1.0.0] - 2026-11-19

### Added

- Q_ASSIST_OPTIONS bit 2 applies Q_ASSIST_DELAY to the airspeed assist trigger, so a transient pitot dip no longer starts an assist episode
- LightWare I2C filtered rangefinder types: RNGFNDx_TYPE 94 (median first return) and 95 (median last return)
- TECS_OPTIONS bit 4 (16) HDEM_LAG_FF applies the autoland height-demand lag compensation to all height control, correcting a chronic low altitude miss in terrain following
- TECS_OPTIONS bit 3 (8) HDEM_NO_RETRACT stops TECS shrinking its own climb-rate limit while pitch, throttle or the energy-rate demand is clipped
- Q_TRANS_HOLD holds attitude and heading with the VTOL controller through the forward transition airspeed wait, bounded by Q_TRANS_HDG_ERR and Q_TRANS_YAW_SCL
- Q_TRANS_MIN_T and Q_TRANS_LIFT stop the airspeed wait ending before a minimum time or while the lift motors are still carrying the aircraft

### Fixed

- LightWare I2C filtered drivers returned about 1.95 m instead of 96 m out of range, from centimetres being read as metres when max_distance_cm() became max_distance()
- Fixed wing autotune no longer cuts P and D on its first completed event after every boot
- Fixed wing autotune pauses while the VTOL motors are assisting, in Q assist, the transition timer, the landing airbrake and any VTOL mode
- A rangefinder below its minimum range is treated as zero height on the ground and in VTOL takeoff, as it already was in VTOL land final, so GPS height error can no longer release the VTOL motors or the forward-throttle scaler while the aircraft is on the pad

### Notes

- Both TECS_OPTIONS bits default off and take effect without a reboot. 24 enables both; an aircraft already using bit 1 needs 26
- All five Q_TRANS_ parameters default to leaving the transition unchanged
- The rangefinder-on-ground fix is the only change in this release not behind an option; it alters nothing in flight, so TERRAIN_OFS_MAX can now be chosen for flight alone
