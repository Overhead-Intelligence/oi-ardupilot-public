### Fixed

- **The stall protection never asks for more than `AIRSPEED_MAX`, also when `AIRSPEED_STALL` is not set.** With `STALL_OPTIONS` bit 0 on and `AIRSPEED_STALL` at 0 (its default), a hard pull-out raised the minimum airspeed with the measured load without a limit: in SITL TECS was asked for up to 40 m/s with `AIRSPEED_MAX` at 30. The measured load is now held to what `AIRSPEED_MAX` allows in that case too.
- **A pitch limit left over from before a mode change is dropped, and the log no longer shows it as active.** Back in AUTO from FBWA the first pitch demand could still be held to the old limit, and `STLP.Act` read "pitch limit on" for a whole VTOL landing approach, where the limit does not run.

### Changed

- **The gust margin has its own switch (`STALL_GUST_K` now defaults to 0).** `STALL_OPTIONS` 15 no longer turns it on with the load limits, so the two can be flown one after the other. In rough air the margin sets the speed the aircraft flies, at a cost in endurance, and it has not flown yet. Values to try are 2, then 3.
- **The stall protection's pitch limit lets the nose back up slower, at no more than 15 deg/s, and stays out of the way when the aircraft is fast.** Before, the nose came straight back up into the next stall while the bank was still overshooting. The nose is no longer pushed further down while the allowed load is above 2.5 g, faster than about 1.7 times `AIRSPEED_STALL`, or at `AIRSPEED_MAX` and above. In ten-minute SITL flights, 19 with an overshooting roll loop had 38 departures and now have none, and 16 in strong turbulence had 73 and now have none.
- **The pitch limit asks for less of a descent the further the aircraft is under its height, and for none from 7 m down.** In rough air each gust pushed the limit further down and the nose with it. The aircraft still dips: in SITL typically 9 m in light turbulence, where it was mostly 5 to 7 m, and 11 to 14 m in strong turbulence, where it was up to 100 m. The price is more brief stalls in rough air. This gives way while the bank is more than 6 deg beyond its demand, because there giving up height is what unloads the wing. So it is not a floor near the ground.
- **The dynamic roll limit (`STALL_OPTIONS` bit 1) acts only with the pitch limit (bit 2) set as well.** With only the bank limited the nose goes on rising, and the wing carried more load in SITL than without any protection.

### Notes

- **The stall protection does not get the aircraft out of a stall.** It only makes one less likely. In light turbulence a gust still stalled the wing in a turn at cruise speed in 12 of 650 ten-minute SITL flights, and nine of those fell 83 to 121 m, because TECS keeps asking for nose-up. Without the limit on the dip it was 5 of 651. Try it with height to spare.
