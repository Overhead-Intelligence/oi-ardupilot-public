### Fixed

- **The stall protection never asks for more than `AIRSPEED_MAX`, also when `AIRSPEED_STALL` is not set.** With `STALL_OPTIONS` bit 0 on and `AIRSPEED_STALL` at 0 (its default), a hard pull-out raised the minimum airspeed with the measured load without a limit: in SITL TECS was asked for 39 m/s with `AIRSPEED_MAX` at 30. The measured load is now held to what `AIRSPEED_MAX` allows in that case too.
