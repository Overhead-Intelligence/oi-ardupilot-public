### Fixed

- **The stall protection never asks for more than `AIRSPEED_MAX`, also when `AIRSPEED_STALL` is not set.** With `STALL_OPTIONS` bit 0 on and `AIRSPEED_STALL` at 0 (its default), a hard pull-out raised the minimum airspeed with the measured load without a limit: in SITL TECS was asked for up to 40 m/s with `AIRSPEED_MAX` at 30. The measured load is now held to what `AIRSPEED_MAX` allows in that case too.
- **A pitch limit left over from before a mode change is dropped, and the log no longer shows it as active.** Back in AUTO from FBWA the first pitch demand could still be held to the old limit, and `STLP.Act` read "pitch limit on" for a whole VTOL landing approach, where the limit does not run.

### Changed

- **The stall protection's pitch limit lets the nose back up slower, at no more than 15 deg/s, and stays out of the way when the aircraft is fast.** Before, the nose came straight back up into the next stall. The nose is no longer pushed further down while the allowed load is above 2.5 g, faster than about 1.7 times `AIRSPEED_STALL`, or at `AIRSPEED_MAX` and above.
- **While that limit holds the nose down, the throttle makes up the missing height.** TECS showed the throttle no more height error than the aircraft had speed over its minimum, so a low, fast aircraft went on sinking at part throttle. With both changes 1 of 48 ten-minute SITL flights in light turbulence lost control instead of 10, and 2 of 24 in strong turbulence instead of 24.
- **The gust margin has its own switch (`STALL_GUST_K` now defaults to 0).** `STALL_OPTIONS` 15 no longer turns it on with the load limits, so the two can be flown one after the other. The value to try is 2. With it none of 384 SITL flights in light to strong turbulence lost control, against 23 without it. In rough air it sets the speed the aircraft flies, at a cost in endurance: 0.6 m/s more in light turbulence and 1 m/s in strong. It has not flown yet.
- **The dynamic roll limit (`STALL_OPTIONS` bit 1) acts only with the pitch limit (bit 2) set as well.** With only the bank limited the nose goes on rising, and the wing carried more load in SITL than without any protection.

### Notes

- **The stall protection does not get the aircraft out of a stall.** It only makes one less likely. In light turbulence 9 of 264 SITL flights still lost control, and eight of them fell 47 to 160 m, because TECS keeps asking for nose-up. In rough air the aircraft also flies under its height without a stall: typically 11 m in light turbulence and 28 m in strong. Try it with height to spare.
- **`AIRSPEED_STALL` has to be right.** Set 1.5 m/s too low, 16 of 48 SITL flights in light turbulence lost control instead of 1, and the gust margin did not help. If in doubt set it high: 1 m/s too high cost no flight, only about 2 m/s more speed in light turbulence.
