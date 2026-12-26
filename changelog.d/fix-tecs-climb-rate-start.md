### Fixed

- **TECS no longer believes a huge climb rate for about two seconds when the velocity estimate goes away in flight.** With GPS lost and then the EKF, TECS works out its own climb rate from the barometer and accelerometers, but started from the height at which it last did so, or from 0: in simulation at 150 m the climb rate was wrong by up to 370 m/s. It now starts from the present barometer altitude, also after a pause of more than a second, and is wrong by less than 1 m/s after losing the EKF. Nothing changes while the EKF or GPS gives a velocity
