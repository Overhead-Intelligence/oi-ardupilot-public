### Added

- Optional path following in place of L1 for normal fixed wing flight, set with `PATH_OPTIONS` (0, off, by default). It starts each turn early enough to end on the next line, allows for wind and for how fast the aircraft rolls, limits how fast the demanded bank changes at a waypoint, and limits bank at low airspeed so that a turn soon after a transition is less likely to stall. Takeoff, landing and VTOL flight stay with L1.
- Optional height path for terrain following (`PATH_OPTIONS` bit 2): the climb is planned over the ground ahead, including the ground a turn may pass over, and TECS follows it without the usual filter delay and with power for the climb from its start. Bit 3 corrects the terrain map with a downward rangefinder. The plan is logged in `HPTH`.
