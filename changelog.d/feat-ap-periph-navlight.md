### Added

- **AP_Periph firmware for OI's DroneCAN wingtip nav lights, boards `OI-NavLight-2` and `OI-NavLight-W`.** `OI-NavLight-2` is the red and white or green and white light (a steady colour nav light and a white anti-collision strobe on one board), `OI-NavLight-W` the white strobe. Both use the TBS-L431 board definition, board id (5252) and bootloader, and report `org.ardupilot.OI-NavLight-2` or `org.ardupilot.OI-NavLight-W`. The strobe flashes on the node's own timer from power-up. DroneCAN hardpoint commands, the flight controller's light command (`dronecan.protocol.FlexDebug` 60001, sent by a lighting script) and `NotifyState` set what the lights show, and each light reports its temperatures and status (`FlexDebug` 60000). The code is compiled only for boards that define `AP_PERIPH_NAVLIGHT_GPIO`; other boards build as before.
- The light boards default to `CAN_BAUDRATE=500000`, like `OI-Airspeed`. Lights running the earlier images start at 1 Mbit/s until they are updated.

### Notes

- **A CAN update of a light needs a 1 Mbit/s bus.** The TBS-L431 bootloader runs CAN at 1 Mbit/s whatever the application's rate, so a light on a 500 kbit/s bus is updated on a 1 Mbit/s bench bus or over SWD. After the update a light with no stored rate starts at 500 kbit/s and leaves the 1 Mbit/s bus.
- The release files do not include the light images yet.
