### Added

- **CAMn_COMPID sets the MAVLink component ID a MAVLinkCamV2 camera is found at.** 0 keeps the old 100 plus the camera slot; 7 to 255 uses that ID, so camera slot 1 can drive a camera at component 101. Backported from upstream ArduPilot (ArduPilot/ardupilot#34276)
