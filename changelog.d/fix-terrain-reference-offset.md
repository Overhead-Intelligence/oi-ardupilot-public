### Added

- **TERRAIN_OPTIONS bit 3 and TERRAIN_OFS_FIX set a fixed terrain reference offset for a site.** With the bit set, the offset applied to terrain data from arming is TERRAIN_OFS_FIX, limited by TERRAIN_OFS_MAX, instead of the height difference measured at arming. For aircraft whose altitude comes from GPS, where the measured offset carries one GPS height reading into the whole flight. Off by default
- **The height difference at arming is reported and logged on every arming, also with TERRAIN_OFS_MAX at 0.** The message `Terrain: offset X m, arming sample Y m` and a new TOFS log record hold the sample, the applied offset, TERRAIN_OFS_MAX and whether the fixed offset was used. A warning is sent when the sample and the applied offset are more than 6 m apart
