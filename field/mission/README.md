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

FAR uses the original requested XY for arrival. At each row the robot stops within 0.40 m of the given XY for at least 0.35 s, sends Sit (1009) once, holds a confirmed stable sitting posture for at least two seconds, then sends RiseSit (1010) once. Every row, including the last, requires a confirmed return to standing. The navigation guard accepts at most 0.30 m of FAR endpoint displacement. The field defaults cap forward and lateral commands at 0.50 m/s per axis and yaw at 1.0 rad/s. A blocked route times out, stops the robot and records the row. A terminal FAR result never starts TARE. An empty file completes with zero destinations. Both modes accept an independent stop via `./mission stop`.

**Posture feedback.** FAR reads `/lf/sportmodestate` and records the standing body height and pitch immediately before Sit. It looks for mode 10 and a height drop of at least 4 cm or a pitch change of at least 0.15 rad from that baseline. The continuous hold uses successive fresh measurements, with body speed ≤0.07 m/s, angular speed ≤0.15 rad/s and height/pitch within 1.5 cm / 0.04 rad of the first stable sample. Motion resets the hold. After RiseSit, standing requires mode 0, 1 or 3, height and pitch back near the original standing pose and 0.35 s of stable feedback. These tolerances are integration settings subject to on-robot verification. Firmware mode definitions and command IDs come from the [Unitree Sport state documentation](https://github.com/unitreerobotics/unitree_ros2#1-sportmode-state) and [Go2 Sport client](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/unitree_sdk2py/go2/sport/sport_client.py).

During each posture transition the driver suppresses gait commands. A rejected posture command, stale feedback or a 12 s posture timeout ends the mission on its current row. The mission records the confirmed seated duration and standing confirmation in `mission.json`.

**Frames.** The CSV uses the competition start-marker frame. By default the robot starts at (0.250, 0.375) m facing +X. FAR registers that body pose to the first ready P9 body pose in `camera_init`, then applies the same transform to every row. This assumes the robot stays at the declared pose during startup. A restart away from the mark requires a known marker-frame pose, for example `./mission far targets.csv --start-pose 3.1 -1.7 90` (yaw in degrees). Run 2 requires this argument. TARE takes no target CSV.

**Competition entry.** Put the selected command in the executable `~/competition/start` with an absolute repo path. For example, if cloned in `~/go2-p9-missions`, the FAR entry is:

```bash
#!/bin/bash
exec "$HOME/go2-p9-missions/mission" far "$HOME/competition/victim_location_estimates.csv"
```

Use `exec "$HOME/go2-p9-missions/mission" explore` for a TARE run. Set the executable bit with `chmod +x ~/competition/start`. During an organizer launch, both commands wait for `~/competition/go` matching `SAR_RUN`. During practice without `SAR_RUN`, the launch proceeds directly. Build before the slot. CSV navigation performs the sit report at each supplied coordinate. TARE explores independently. The supplied coordinates determine where FAR reports; visual victim confirmation is outside this mission.

**Results.** The launcher prints the run directory under `~/p9-explore/runs/upstream-{far,explore}-*`. FAR writes `route.json` (input coordinates), `mission.json` (frame anchor, transformed destinations, reached rows, final status and reason), `navigation-events.jsonl` and P9 localization/map output. TARE uses the upstream indoor exploration entry and writes P9 map output and ROS logs to the run directory.
