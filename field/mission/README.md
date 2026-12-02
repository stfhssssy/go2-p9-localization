# Autonomous Go2 field missions

Both commands run in the foreground on the calibrated Caffeine deployment. Choose one per run. Launching either mission authorizes autonomous Sport movement once its inputs are ready. The Go2 must already be standing in sport mode. The existing calibration, RealSense camera launcher and clock sync are read from `~/p9-explore`. Both entries use the same process lock.

```bash
# Run this on the robot before the slot, with the existing ARM64 release loaded.
./mission build

# Follow a no-header file of marker-frame x,y positions in metres, in file order.
./mission far "$HOME/competition/victim_location_estimates.csv"

# Or start upstream indoor TARE exploration from the current pose.
./mission explore
```

FAR uses the original requested XY for arrival. The body must remain within 0.40 m over fresh odometry for 0.35 s before advancing. The navigation guard accepts at most 0.30 m of FAR endpoint displacement. The field defaults cap forward and lateral commands at 0.50 m/s per axis and yaw at 1.0 rad/s. A blocked route times out, stops the robot and records the row. A terminal FAR result never starts TARE. An empty file completes with zero destinations. Both modes accept an independent stop via `./mission stop`.

**Frames.** The CSV uses the competition start-marker frame. By default the robot starts at (0.250, 0.375) m facing +X. FAR registers that body pose to the first ready P9 body pose in `camera_init`, then applies the same transform to every row. This assumes the robot stays at the declared pose during startup. A restart away from the mark requires a known marker-frame pose, for example `./mission far targets.csv --start-pose 3.1 -1.7 90` (yaw in degrees). Run 2 requires this argument. TARE takes no target CSV.

**Competition entry.** Put the selected command in the executable `~/competition/start` with an absolute repo path. For example, if cloned in `~/go2-p9-missions`, the FAR entry is:

```bash
#!/bin/bash
exec "$HOME/go2-p9-missions/mission" far "$HOME/competition/victim_location_estimates.csv"
```

Use `exec "$HOME/go2-p9-missions/mission" explore` for a TARE run. Set the executable bit with `chmod +x ~/competition/start`. During an organizer launch, both commands wait for `~/competition/go` matching `SAR_RUN`. During practice without `SAR_RUN`, the launch proceeds directly. Build before the slot. Navigation and exploration do not identify a victim or perform the competition sit/report action.

**Results.** The launcher prints the run directory under `~/p9-explore/runs/upstream-{far,explore}-*`. FAR writes `route.json` (input coordinates), `mission.json` (frame anchor, transformed destinations, reached rows, final status and reason), `navigation-events.jsonl` and P9 localization/map output. TARE uses the upstream indoor exploration entry and writes P9 map output and ROS logs to the run directory.
