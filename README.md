# MRU Transform

This ROS node listens to Motion Reference Unit topics and publishes transforms to `/tf`. Odometry is also published.

Multiple sensors can be configured in a priority list and the node can fallback to secondary sensors if the primary one stops providing data.

This node is designed for integrated sensors that combine a GPS with an IMU to provide complete position and attitude solutions.

## Sensor topics

Each sensor is expected to publish on three topics:

- position: `sensor_msgs/msg/NavSatFix`
- orientation: `sensor_msgs/msg/Imu`
- velocity: `geometry_msgs/msg/PoseWithCovarianceStamped`

Only the linear component of the velocity message is used. It describes velocity of the sensor in an ENU frame. The frame_id should reflect the sensor's frame.

## Frames

A `map` frame is created at its origin, which is the first position fix unless a map origin is configured (see [Map origin](#map_origin_latitude-and-map_origin_longitude)). An `earth` frame is also created and a transformation from ECEF to ENU used by the `map` frame is published. A null transformation from `map` to `odom` is also published. Finally, a transformation from `odom` to `base_link` is published with each sensor update.

Additional frames are published which may be useful in special cases, such as a sensor that publishes data that is already corrected for pitch and roll. The `base_link_north_up` represents a frame at the `base_link` location without any orientation applied. A level frame with only heading applied is also published as `base_link_level`.

## Odometry

`odom` (`nav_msgs/msg/Odometry`) is published once per velocity sample, stamped with the velocity's stamp. Its twist is the velocity rotated into `base_link`; its pose and angular velocity come from the position and orientation samples **nearest that stamp** ([#55](https://github.com/rolker/mru_transform/issues/55)). Before #55 they were whatever had arrived last, so when the velocity was processed before its cycle's pose, the previous pose went out under the new stamp. `/tf` was not affected.

**Matching rule.** For each of position and orientation, the sample whose stamp is nearest the velocity stamp, ties to the earlier. Nearest, not interpolated: with a 10 Hz attitude out of phase with velocity the pose can be up to half the slowest pose stream's period from the stamp (0.05 s at 10 Hz). Interpolation (linear position, slerp attitude) is a possible later step.

**Waiting.** The nearest sample is known only once a sample at or after the stamp has arrived, so a velocity is held until each pose stream has one, and published by the callback that delivers it. It is held at most `odom_max_wait` of node clock (default 0.3 s); the first callback after that publishes it with the nearest sample there is and a `WARN` (throttled to one per 5 s per stream) naming the stream and how far its sample was. No timer runs: if every stream stops, the last held velocities stay until the next sample. At most 32 velocities wait; past that the oldest goes out the same way. A stream is **not** waited for when it:

- has **never delivered**: published at once with zero position or identity orientation, as before #55;
- is **slow**: the lower median of its last 8 stamp gaps (judged once 2 gaps are seen) is above `odom_max_wait`, e.g. a 1 Hz NMEA heading. Waiting could not help, so there is no added latency; logged at `DEBUG` only. While the first 2 gaps are being seen (the first 2 s of a 1 Hz stream) its velocities are held as for any stream, and the release is logged at `DEBUG`, not `WARN`;
- is **stale**: its newest sample was received more than `sensor_timeout` ago (node clock, receipt time rather than stamp, so a source with an offset clock does not look stale). Published at once with the newest sample and a throttled `WARN`. During the first `sensor_timeout` after a stream stops, its velocities are still held up to `odom_max_wait` each.

Nothing is dropped and the rate is unchanged, and messages go out in stamp order. Each stream reaches the matching with strictly increasing stamps: the sensor arbitration passes a sample on only when its stamp is newer than the last one it passed, also across a failover, so after a failover to a velocity source whose clock lags, nothing is published until that clock catches up with the last stamp. (A velocity stamped older than one already published, possible only when the update functions are called directly, is published at once with the nearest samples, after the newer one; nothing already out is reordered.) After a failover of a pose stream to a device whose clock is offset by d from the velocity's, the match picks the sample whose stamp is nearest, which was measured up to about d earlier or later: the pose content changes, not only the latency. It stays consistent with `/tf` at the same stamps, and the history (2 x `odom_max_wait` behind the newest sample) caps how far back it can reach, about 0.6 s; a sample a waiting velocity still needs is kept even after a forward stamp jump. After a failover the gap history also mixes two sources' clocks and rates: the median can stay on the old source's period for up to about 8 pose samples, and during that time velocities may be held when they need not be, or not held when they should be (several can arrive between two pose samples). Each is still published, with the nearest sample there is.

**Clock not yet set.** Under `use_sim_time` the node clock reads 0 until the first `/clock`. No wait can expire and nothing can go stale then, so nothing waits: each velocity is published at once with the nearest samples there are, with no log. Waiting starts with the clock.

**Clock stepping back.** If the node clock steps back (a system clock step at boot, or `/clock` restarting), a waiting velocity received "in the future" counts as expired and goes out at the next callback, and a stream whose newest sample was received "in the future" counts as stale until its next sample, so nothing waits for the clock to catch up.

**Latency.** Up to one period of the slowest pose stream that is faster than `odom_max_wait`, capped at `odom_max_wait`. Expected per boat:

| Boat / feed | Pose streams | Added latency |
|---|---|---|
| asv_sim, VRX, ben on posmv | one source, matching stamps | none (the pose arrives with or before the velocity) to a few ms |
| SBG at 50 to 200 Hz | fast attitude | at most 20 ms |
| bizzyboat on the FCU | 10 Hz `mavros/imu/data`, out of phase | up to 0.1 s, about 0.05 s on average |
| seafloor echoboat | `imu/data` at 4 to 10 Hz | up to 0.25 s (one period at 4 Hz); the average depends on the phase between feeds, see the next row |
| izzyboat mavros, measured (see below) | `imu/data` at 6.4 to 7 Hz, stamp trails the position by a near-fixed 0.075 to 0.08 s | typically under about 0.1 s; about one period (0.15 to 0.25 s) only around a dropped IMU sample; a gap of 0.5 to 0.6 s reaches the `odom_max_wait` cap with a `WARN` |
| 1 Hz streams (NMEA heading on molab, lr30) | slow | none (not waited for) |
| a stream that stopped | stale | none after `sensor_timeout`; up to `odom_max_wait` per message before |

The izzyboat row comes from the bag check in the [comment on issue #55](https://github.com/rolker/mru_transform/issues/55#issuecomment-7414905047): two rosbag2 recordings from 2025-04-15 (1952 s and 5375 s) of `/izzy/mavros` `global_position/raw/fix`, `imu/data` and `global_position/raw/gps_vel`. All three run at 6.4 and 7.0 Hz, with a median stamp gap of 0.14 to 0.16 s. Position and velocity share a stamp (the same GPS message); the IMU stamp trails it by a median of 0.075 to 0.08 s (p95 0.085 to 0.089 s, max 0.135 s). IMU gaps over 0.3 s are 0.43 % and 0.15 % of samples, about one every 40 s and every 100 s. This is izzyboat from April 2025, not the current BizzyBoat, whose 2026 bags carry only `/bizzy/odom`, so the "bizzyboat on the FCU" row above is not verified by it (the measured mavros rate is 6.4 to 7 Hz, not 10 Hz). The figures come from header stamps, not from a measured `/odom` delay.

Unverified feeds (ben's `oem` fallback, lr30 sentence rates, molab AIS) should be checked in a bag (`ros2 topic delay`, or the header stamps) to place them in this table.

## Parameters

### ~sensors

A list of sensors which will be used in order. Each sensor entry has a name and a map of topics.

```yaml
/**:
  ros__parameters:
    # you must "forward declare" the sensors so they can declare 
    # their sub params
    sensor_names:
    - posmv
    - gps
    # then configure the actual sensors
    sensors:
      posmv:
        topics:  
          position: 'sensors/posmv/position'
          orientation: 'sensors/posmv/orientation'
          velocity: 'sensors/posmv/velocity'
      gps:
        topics: 
          position: 'sensors/gps/position'
          orientation: 'sensors/heading' 
          velocity: 'sensors/gps/velocity'
```
    
If no sensors are found, a default sensor will be created with topics `position`, `orientation` and `velocity`.
    
### ~map_origin_latitude and ~map_origin_longitude

Optional pre-defined map origin, in degrees. Without it the `map` frame is anchored at the first position fix, so its origin depends on where the boat happens to be when the node first gets a fix. With it, every boat or restart that uses the same values gets the same `map` frame.

```yaml
/**:
  ros__parameters:
    map_origin_latitude: 43.0
    map_origin_longitude: -70.0
```

- Both or neither. Only one set, a non-finite value, a latitude outside [-90, 90] or a longitude outside [-180, 180] stops the node at startup (a `FATAL` message with the reason, exit code 1). The values are validated before the odometry publisher, the transform broadcaster and the node's services are created. Integer and double values are both accepted (`43` and `43.0`); any other type (a string, a boolean) stops the node.
- **A bad origin takes only this node down.** The rest of a launch keeps running, so a boat can be up without the `map` frame, `odom` or the `map_tide` inputs. After a change to the origin, look for the `mru_transform failed:` FATAL line.
- The origin is on the WGS84 ellipsoid: its altitude is always 0. This is mru_transform's own convention, as it is for the first-fix anchor, and it is not configurable.
- Read once at startup. Setting these parameters on the running node is rejected ("restart the node to change it").
- The node logs the anchor it used (configured or first fix) at `INFO` when the map frame is created.

**`reset_map_frame`** (`std_srvs/srv/Trigger`):

- If the map is already anchored, the next position fix becomes the new origin, **even if an origin is configured**. The configured origin no longer applies until the node restarts. The service response message says so.
- If no position fix has anchored the map yet, there is nothing to re-anchor: a configured origin is kept and the first fix uses it. The response message says so.

### ~map_maximum_height_error

Default `0.5` (metres). The `map` frame is a flat tangent plane, so its height error grows with the horizontal distance `d` from its origin as about `d²/2R` ([#48](https://github.com/rolker/mru_transform/issues/48)). When that estimate exceeds this value, `updatePosition` logs a `WARN` giving the distance, the estimated error and the remedy: configure `map_origin_latitude`/`map_origin_longitude` near the work area. The WARN repeats every 10 s for as long as the bound is exceeded. Restarting the node or calling `reset_map_frame` near the work area also fixes it, but moves the `map` frame under everything that uses it (planners, CUBE, `map_tide`, displays), so do that between missions. Nothing is refused or dropped. The default corresponds to about 2.5 km from the origin.

`d` is the horizontal distance (`sqrt(x² + y²)`) of the position fix in `map`, before the sensor offset is applied, and `R` is the mean Earth radius (6371008.8 m). It is an estimate, not a bound: the local radius of curvature differs from the mean by up to about 1%. The check applies to the origin however it was set, including a first-fix anchor. Must be a number (integer or double), finite and greater than 0, otherwise the node stops at startup. Read once at startup, like the origin.

### ~base_frame, ~map_frame and ~odom_frame

Override the frame_id's which default to `base_link`, `map` and `odom`. 

### ~odom_topic

The topic used to publish odometry messages. Defaults to `odom`.

### ~odom_max_wait

Default `0.3` (seconds of node clock). How long a velocity may wait for the position and orientation samples at or after its stamp before it is published with the nearest ones there are (see [Odometry](#odometry)). It also sets what counts as a slow stream (period above it, not waited for) and the history kept (samples up to twice it behind the newest, at least two). Must be a number, finite and at least 1 ns, otherwise the node stops at startup. A value above 60 s is clamped to 60 s, with a `WARN` saying so. Read once at startup; a runtime set is refused.

### ~sensor_timeout

Default `1.0` (seconds). A sensor whose newest sample is older than this is skipped in favour of the next one in the `sensors` list. `odom` also stops waiting for a pose stream whose newest sample was received longer ago than this (see [Odometry](#odometry)).

## chart_datum_node

`chart_datum_node` publishes the `map → chart_datum` (MLLW) and
`map → chart_datum_mhhw` TF transforms — the static vertical offset between the
WGS84 ellipsoid (`map`) and the chart datum at the boat's current position. It
resolves the datum from several sources so the boat works on and off NOAA VDatum
coverage (e.g. inland lakes).

### Resolution order

At each recompute the datum is resolved by this precedence (first match wins;
within a config pass, the first matching entry in file order wins):

1. **`lake_datum` param** (if set) — wins outright everywhere.
2. **config entries with `override: true`** whose polygon contains the boat.
3. **VDatum** (PROJ + NOAA grids) where it has coverage.
4. **config entries with `override: false`** (the default) whose polygon
   contains the boat — fills VDatum gaps.
5. **Nothing matches** — `chart_datum` is **not published**; navigation
   continues on the ellipsoidal `map` / `map_tide`, and a warning is logged.
   (`chart_datum` is intentionally optional, per the marine TF frame design.)

The active source is logged on change and published on the latched
`datum_source` topic (`std_msgs/String`: `vdatum`, `polygon:<name>`, `param`, or
`none`) so consumers and operators can tell a surveyed datum from `none`.

**Where the implementation lives.** Neither the precedence chain nor the
VDatum/PROJ query is in this package. Both are
[`marine_vertical_datum`](https://github.com/rolker/unh_marine_autonomy/tree/jazzy/marine_vertical_datum)
(core_ws, ROS-free), shared with the chart importers and CAMP so every consumer
resolves a datum identically — [ADR-0010](https://github.com/rolker/unh_marine_autonomy/blob/jazzy/docs/decisions/0010-geospatial-world-model.md)
D6. `chart_datum_node` is the ROS wrapper over it: parameters, TF, lifecycle.
The polygon config format is documented by the example below, but it is parsed
upstream — `load_datum_config` lives in the library.

### Parameters

| Parameter | Default | Description |
|---|---|---|
| `geoid_grid` | `""` | PROJ geoid grid (`.tif`) for ellipsoid → NAVD88. Needed for VDatum. `chart_datum_launch.py` overrides this to `~/data/world/datum/geoid/us_noaa_g2018u0.tif` (see [VDatum grids](#vdatum-grids)). |
| `vdatum_grid_dir` | `""` | Directory of VDatum `*_mllw.gtx` / `*_mhhw.gtx` grids. Empty disables VDatum (non-fatal). `chart_datum_launch.py` overrides this to `~/data/world/datum/vdatum` (see [VDatum grids](#vdatum-grids)). |
| `datum_config_path` | `""` | Path to a polygon→datum YAML (see `config/datum_polygons.example.yaml`). Empty = none. A malformed file fails `on_configure`. |
| `lake_datum` | NaN (unset) | Fixed `chart_datum` height (m, rel. ellipsoid) that overrides VDatum/config everywhere. For quick one-offs/testing. |
| `lake_datum_mhhw` | NaN (unset) | Optional fixed MHHW height to accompany `lake_datum`. |
| `recalc_interval` | `60.0` | Seconds between position-based datum recomputes. Must be finite and > 0; `on_configure` fails otherwise. |
| `publish_rate` | `1.0` | Hz at which cached transforms are republished. Must be finite and > 0; `on_configure` fails otherwise. An infinite rate would arm a zero-period timer. |

### VDatum grids

**This package does not ship, download, or install datum grids.** Under
[ADR-0010](https://github.com/rolker/unh_marine_autonomy/blob/jazzy/docs/decisions/0010-geospatial-world-model.md)
D5/D6 the grids live wherever imports run — dev machines and the boat as
offline tooling — and never in the navigation runtime. The canonical on-host
location is the world tree
([unh_marine_autonomy#288](https://github.com/rolker/unh_marine_autonomy/issues/288)):

```
~/data/world/datum/geoid/us_noaa_g2018u0.tif   ellipsoid → NAVD88
~/data/world/datum/vdatum/                     NAVD88 → MLLW/MHHW (*.gtx)
```

Provisioning is `enc_updater`'s datum provisioner
([s57_tools#37](https://github.com/rolker/s57_tools/issues/37)), which fetches
the SHA-256-pinned geoid and the configured VDatum bundles. Configure
`vdatum_bundles` in the platform's `enc_updater` config (`MENHMAgome23_8301`
for the Gulf of Maine) and run the updater on the host.

`chart_datum_launch.py` defaults `geoid_grid` and `vdatum_grid_dir` to the
world-tree paths above. Those defaults are `os.path.expanduser`-ed, so they
resolve against the **launching process's** `HOME` — a unit or container that
runs the stack as a different user than the one the provisioner populated
resolves somewhere else. Pass absolute paths from the platform launch when the
runtime user is not the provisioning user.

Only the bundles listed in the platform's `enc_updater` config are fetched.
The retired build-time download extracted every US region, so this narrows the
operating envelope: deploying outside a configured bundle's coverage needs a
config edit and a provisioner run **before** travel (the Lewes DE work needed
`DEdelbay33_8301` + `DEVAemb23_8301`, for instance). Verify before deploying:

```
ls ~/data/world/datum/geoid/us_noaa_g2018u0.tif ~/data/world/datum/vdatum/*_mllw.gtx
```

### What absent grids actually cost

VDatum setup failure is **non-fatal to the node** — it logs, disables VDatum,
and still reaches `inactive`. It is **not** harmless to the output, and the
severity depends entirely on what else the deployment configures:

| Deployment | Effect of absent grids |
|---|---|
| A polygon covers the boat (`datum_config_path`), or `lake_datum` is set | Datum still resolves from that entry. Bizzy inside the Massabesic ring is this case. |
| Configured, but the boat is outside every polygon | **No `chart_datum` / `chart_datum_mhhw` TF is published** (resolution order step 5). Bizzy at the Isles of Shoals is this case — there VDatum *is* the datum source. |
| No `datum_config_path` and no `lake_datum` — the launch file's own defaults | **No datum is ever published.** VDatum was the only source. |

So "non-fatal" means the node stays up, not that the datum survives. The
observable signal is the latched `datum_source` topic reading `none`, plus one
`ERROR` (the failed grid scan) and one `WARN` at `on_configure`. Note that a
*missing* `vdatum_grid_dir` logs at `ERROR`, whereas deliberately setting
`vdatum_grid_dir: ""` to disable VDatum logs at `INFO` — prefer the empty
string on hosts that genuinely do not need grids, so a real provisioning gap
stays visible as an error.

Hosts upgrading past the build-time download can reclaim the orphaned copies,
which nothing reads any more and `colcon` never prunes:

```
rm -rf ~/.cache/mru_transform <colcon-install>/mru_transform/share/mru_transform/data
```

### Config file

See [`config/datum_polygons.example.yaml`](mru_transform/config/datum_polygons.example.yaml)
for the schema. Heights are signed metres relative to the WGS84 ellipsoid
(negative when the datum is below it), matching the published `map → chart_datum`
translation. **Deployment-specific polygons** (e.g. a real Lake Massabesic datum)
belong in the platform/site config repo, not this generic package — this package
ships only a synthetic example.

> An entry that sets `chart_datum_z` but omits `mhhw_z` publishes `chart_datum`
> without `chart_datum_mhhw`. Downstream, `sea_surface_estimator`'s tide
> plausibility bound needs both frames, so it stays disabled (no-op) for such an
> entry — an acceptable degradation, but worth knowing.

## sea_surface_estimator

`sea_surface_estimator` estimates the water level by averaging the vehicle's
height over a rolling window of odometry — over minutes, the boat's own motion
averages out and what is left is the tide. It publishes the result two ways:

- the **`map → map_tide`** TF transform (`sea_surface_frame`), the accepted
  estimate that other nodes reference soundings and chart layers against;
- the **`tide_estimate`** topic (`std_msgs/Float64`, latched/`transient_local`),
  the *raw* estimate, published for debugging even when the plausibility bound
  below rejects it.

> Those two can disagree. When an estimate falls outside the plausible tidal
> range, `tide_estimate` still carries it but `map_tide` is not broadcast — the
> topic is the raw number, the frame is the accepted one. **Consumers that need
> the tide the system stands behind must read the frame, not the topic.**

### The water line, not the vehicle frame

The averaged Z comes from `odom.pose.pose.position.z`, which is the height of
the **vehicle** frame (the odometry's `child_frame_id`, typically `base_link`) —
not of the water line. Published as-is it is low, or high, by whatever the
vertical offset between the two happens to be: 0.030 m on BizzyBoat, and
metre-scale on a platform whose origin sits at deck level.

Set **`water_line_frame`** to the URDF frame at the water line and the node
looks the vehicle→water-line lever arm up from TF and applies it. The lever arm
is *rotated by each sample's attitude* before its vertical component is taken,
so a large lever arm stays correct in a seaway.

Behaviour depends on the parameter:

| `water_line_frame` | Behaviour |
|---|---|
| unset (default) | No correction. `map_tide` is the **vehicle frame's** height, the node's pre-2026-08 behaviour. Logged as a warning at configure time so the omission is visible rather than assumed. |
| set and resolvable | The lever arm is applied to every sample. |
| set but **not** resolvable in TF | **Nothing is published** — no `map_tide`, no `tide_estimate` — and an error is logged on every throttle interval. A configured correction that cannot be applied is a misconfiguration, not a degraded mode: publishing (and latching) a tide known to be wrong by the whole lever arm would push that error into every sounding downstream. |

The frame is expected to be **static** (it comes from the URDF). One lookup is
cached and re-read every 10 s; if the lever arm moves, that is logged as a
warning rather than silently changing the tide.

Note that applying a metre-scale correction can move an estimate that used to
sit inside the plausible tidal range outside it — check `tide_range_margin` and
the `chart_datum` / `chart_datum_mhhw` heights if `map_tide` stops being
published after configuring this parameter.

### Parameters

| Parameter | Default | Description |
|---|---|---|
| `sea_surface_frame` | `map_tide` | Child frame of the broadcast sea-surface transform. |
| `water_line_frame` | `""` | URDF frame at the water line. Empty disables the correction (see above). |
| `minimum_buffer_duration` | `5.0` | Seconds of odometry required before anything is published. Must be finite and **strictly less than** `maximum_buffer_duration` or `on_configure` fails (see below). A negative value is clamped to 0 — note that `ros2 param get` still reports the number you set, not the clamped 0 the node is using, and that a clamped 0 means the first estimate after every configure is a single unsmoothed sample. |
| `maximum_buffer_duration` | `30.0` | Seconds of odometry kept in the averaging window. Must be finite; a negative or non-finite value fails `on_configure` (see below). |
| `chart_datum_frame` | `chart_datum` | MLLW frame used for the plausibility bound. Empty disables the bound. |
| `mhhw_frame` | `chart_datum_mhhw` | MHHW frame used for the plausibility bound. Empty disables the bound. |
| `tide_range_margin` | `2.0` | Multiplier on the MLLW→MHHW range allowed beyond each end (storm surge, extreme tides). Negative values are clamped to 0. |

The plausibility bound needs **both** datum frames; if either is missing (or
either parameter is empty) it is disabled and every estimate is accepted.

Odometry samples with a non-finite `position.z`, and non-finite attitudes, are
rejected rather than averaged — a NaN would pass straight through the bound
(every comparison against NaN is false) and latch on `tide_estimate`.

### Buffer durations that fail `on_configure`

`on_configure` refuses three kinds of averaging window, for three different
reasons:

- **A non-finite bound** (`.inf`, `-.inf`, `.nan`, on either parameter) is
  refused because neither is survivable and neither is visible. An infinite
  maximum overflows `rclcpp::Duration::from_seconds()`, and the node then dies
  with an uncaught `std::overflow_error` on its **first odometry message** — a
  boat that configures, activates, and then disappears. A NaN on either bound is
  worse-behaved still: every comparison against NaN is false, so a NaN minimum
  passes both checks below and silently disables the smoothing requirement
  entirely.
- **A negative `maximum_buffer_duration`** is a correctness bug. The retention
  prune drops samples older than `now - maximum_buffer_duration`, so a negative
  maximum puts that cutoff *after* `now` and erases each sample as it arrives.
- **`minimum_buffer_duration >= maximum_buffer_duration`** is refused as
  **policy**. The `(0, 0)` boundary is the case worth being clear about: it used
  to *work* — the prune keeps the just-arrived sample, so the node published the
  instantaneous height with no smoothing at all — and it is refused anyway,
  because this node exists to average and the tide feeds every sounding. Any
  other pair with the minimum at or above the maximum describes a window that
  can never be long enough, so the node would sit there silently never
  publishing.

  Note what this does **not** refuse: `minimum_buffer_duration = 0` with a
  positive maximum is accepted, and its first estimate after every configure is
  a single unsmoothed sample as well — latched on `tide_estimate`. The
  difference is that the window then fills and the node starts averaging, so
  that is a start-up transient; at `(0, 0)` the node is unsmoothed permanently.
  Set a minimum you actually want to average over rather than relying on the
  negative-value clamp above to land on 0.

Correct the parameter and `configure` again: the transition is retryable and the
parameters survive the failure, so the corrected value is what the retry reads.

**A failed configure is a quiet failure, not an interlock.** It leaves the
process **up** in `unconfigured`, publishing no `map_tide` and no
`tide_estimate`, having logged one `ERROR` line in the startup chatter.
`launch_ros`'s `LifecycleTransition` matches neither `inactive` nor
`errorprocessing` on a `FAILURE`, so nothing chains off it, nothing announces
that transitions have stopped, and `respawn` never fires. Nobody should read
"the node refuses to configure" as the boat being stopped — check
`ros2 lifecycle get <node>` when a node comes up silent. The same is true of
`chart_datum_node`'s `publish_rate` / `recalc_interval` validation and of a
malformed `datum_config_path`.

## Credits

Originally Developed by: Roland Arsenault,  University of New Hampshire [Center for Coastal and Ocean Mapping](https://github.com/CCOMJHC)

ROS2 migration: Dr. Kristopher Kransosky, [Seaward Science](https://github.com/SeawardScience)
