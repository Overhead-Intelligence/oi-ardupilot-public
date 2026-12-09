### Fixed

- **Replay corrupted its own IMU data when given a Cube Orange Plus log.** The board logs replay records for 5 IMU instances, a default SITL build of Replay has room for 3, and the extra records were stored past the end of its arrays. Replay now skips records for instances it was not built for and says so once. Ground tool only; no change to vehicle firmware.
