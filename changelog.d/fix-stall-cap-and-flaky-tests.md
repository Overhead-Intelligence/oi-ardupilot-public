### Fixed

- **The stall protection never asks for more than `AIRSPEED_MAX`, also when `AIRSPEED_STALL` is not set.** With `STALL_OPTIONS` bit 0 on and `AIRSPEED_STALL` at 0 (its default), a hard pull-out raised the minimum airspeed with the measured load without a limit: in SITL TECS was asked for 39 m/s with `AIRSPEED_MAX` at 30. The measured load is now held to what `AIRSPEED_MAX` allows in that case too.

### Changed

- **The gust margin has its own switch (`STALL_GUST_K` now defaults to 0).** `STALL_OPTIONS` 15 no longer turns it on with the load limits, so the two can be flown one after the other. In rough air the margin sets the speed the aircraft flies, at a cost in endurance, and it has not flown yet. Values to try are 2, then 3.
