### Added

- **Every release now also carries the locked Remote ID build**, `arduplane-CubeOrangePlus-ODID-L-<tag>.apj`, built for the `CubeOrangePlus-ODID` board from the same commit as the open build. It has Remote ID compiled in and `DID_ENABLE` and `DID_OPTIONS` read-only, and it loads only on a Cube Orange+ that already carries the ODID bootloader. The open build, `arduplane-CubeOrangePlus-<tag>.apj`, is unchanged.
- The release build checks that each image carries its board's id.

### Changed

- **`Tools/bootloaders/CubeOrangePlus-ODID_bl.bin` is replaced with a rebuild that reports the ODID board id (11063).** The copy inherited from upstream reports the open board's id (1063), see [ArduPilot/ardupilot#33897](https://github.com/ArduPilot/ardupilot/pull/33897): it does not lock a board, and a locked board whose bootloader was updated to it would stop booting the locked firmware. Git blob `fd6fa438ce` is replaced by `e21718f835`; the release build pins the new file by SHA-256.

### Notes

- A board running the locked build will not arm without a working Remote ID module and a ground station supplying the aircraft ID and the operator's location, and neither setting can be turned off from a ground station. Use the open build for an aircraft that must stay unlocked.
- The locked build ships as the `.apj` only. There is no with-bootloader image for it: the ODID bootloader is installed separately, once, on a board that has been identified as a Cube Orange+.
- **Both builds' file names contain `CubeOrangePlus`.** A tool that chooses an image by finding the board name inside a file name must be changed to match the whole name before it sees this release, or it can pick the locked image for an open board.
- The open image is rebuilt for this release like any other; nothing in it changes because of the locked build.
