### Fixed

- The AUAV barometer now polls every 50 ms instead of 40 ms to give the sensor more time to finish a conversion. This backports ArduPilot/ardupilot#34588. For a DroneCAN sensor, update the node itself.

### Added

- Releases include `OI-Airspeed` firmware for the AUAV-L10D node as `.apj` and `.bin` files. The peripheral manifest points to the raw binary. The application defaults to `ARSPD_TYPE=17` and `CAN_BAUDRATE=500000`. Other AP_Periph boards still default to 1 Mbit/s unless they override the first port's rate.

### Notes

- **Check the physical board before migrating.** OI nodes running `MatekL431-AUAV` share board ID 1062 and the same node name with genuine Matek hardware. Select the OI image manually only for a confirmed OI board. It has no MSP and its default would report one third of the differential pressure on a 30 inH2O sensor.
- **A fixed 500 kbit/s bus cannot complete a CAN update or recover a bad image.** The stock MatekL431 bootloader runs at 1 Mbit/s even when the application requests an update. Use an isolated bench bus with the application and updater at 1 Mbit/s, or use SWD. For a bad image, the bootloader alone needs the 1 Mbit/s bench bus.
- Verify both settings after migration. Stored values survive, including a saved 1 Mbit/s bench rate. Selecting an unchanged default over DroneCAN does not save it. A node with no stored rate will switch to 500 kbit/s when the OI application starts.
