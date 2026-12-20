### Fixed

- **In a loaded turn, TECS no longer takes lift for forward acceleration.** It measured acceleration along the body's forward axis. At a high angle of attack part of the lift points along that axis, so a hard turn read as speeding up and TECS raised the nose, which added load. Acceleration is now measured along the aircraft's path through the air, from the EKF's velocity and wind. Without those, or below 1 m/s, it falls back to the old method. Backported from ArduPilot/ardupilot#31208 (Paul Riseborough), which is approved upstream but not merged
