### Notes

- **Three upstream fixes for CI failures this version inherited from ArduPilot 4.7.** None changes how an aircraft flies; they were fixed on upstream master and never backported to 4.7.
  - The Plane `WatchdogHome` test failed about one run in three: the simulator's watchdog file could be left empty by the simulated reset, so home was not restored. It is now written to a temporary file and renamed into place (SITL only; ArduPilot/ardupilot#33710).
  - The SITL build occasionally failed with `ar: ... file truncated`: two libraries compiled the same generated DroneCAN file at once. The generated DroneCAN sources are now compiled once into a shared target (ArduPilot/ardupilot#33354). This changes how CAN-enabled boards, the Cube Orange Plus included, are built, not what the code does.
  - The Copter notch and FFT tests (and QuadPlane's equivalent) measured noise during the climb-out and often needed retries. They now wait for a stable hover first (ArduPilot/ardupilot#33506). Upstream notes this reduces the failures rather than removing them.
