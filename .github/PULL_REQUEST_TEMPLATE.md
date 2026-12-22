## Summary

<!-- a one or two line summary of what your PR does here -->

## Flight test

<!--
Required before merge when this changes firmware an aircraft runs: the autopilot, its bootloader,
a CAN node, a build option or a default parameter, even behind a parameter that is off by default.
See "A change that affects flight is flown before it merges" in CLAUDE.md. Fill this in after the
flight; the person who flew it then adds the flight-tested label. Public: the airframe class, not
the aircraft.
-->

- [ ] Does not affect flight: it changes only documentation, `changelog.d/`, `.github/`,
      `Tools/autotest/`, `libraries/SITL/` or `Tools/Replay/`
- Commit flown:
- Airframe class:
- What the flight exercised (mode, phase, parameters as set):
- Result, and where the log is:

## Testing (more checks increases chance of being merged)

- [ ] Checked by a human programmer
- [ ] Tested in SITL
- [ ] Tested on hardware
- [ ] Logs attached
- [ ] Logs available on request
- [ ] Autotest included

## Description

<!-- Describe your changes here -->

<!--
Don't overlook our community's expectations for creating a PR:
https://ardupilot.org/dev/docs/style-guide.html
https://ardupilot.org/dev/docs/submitting-patches-back-to-master.html
https://ardupilot.org/dev/docs/porting.html
-->
