# One-command indoor exploration

On the competition Go2, stand the robot, clear the test area, keep the onsite stop available and close other navigation sessions. Run from the robot login shell with the existing calibrated P9 deployment in `~/p9-explore` and its exploration image loaded.

```bash
./field/upstream-explore/explore
```

The first invocation builds and tests the derived image, then starts live exploration immediately. To do the compilation ahead of the robot slot, run `./field/upstream-explore/explore build`. Later invocations reuse Docker's build cache. The launcher reuses a running RealSense driver or starts the installed IMU driver, measures this session's sensor clock offset, starts P9 and both terrain nodes, then launches exploration once scan-time localization and terrain are available. Ctrl-C in the launch terminal or this command from a second robot shell ends the session and requests StopMove:

```bash
./field/upstream-explore/explore stop
```

The live command allows autonomous motion. The upstream indoor preset initially sends a waypoint **12 m ahead**, has no default rectangular boundary, enables waypoint extension and return-home behavior, and uses the local planner for obstacle avoidance. The Go2 local planner launch's standard autonomy speed is **1.0 m/s**, with a maximum yaw rate of **80 degrees/s**. Choose a test area appropriate for these settings. Hardware standstill is confirmed by the onsite operator.

## Source and interfaces

- The exploration planner and indoor launch/config come from [TARE, humble-jazzy at b6760ad](https://github.com/caochao39/tare_planner/tree/b6760adb4280b379567c76f4e684ce628e28ef71). The build restores upstream source from the verified archive inside the P9 image. Only one C++ parameter declaration is added so Jazzy loads the configured `kUseFrontier` boolean. Initial waypoint, viewpoint planning, coverage, completion and return-to-home code use upstream source.
- The [Go2 autonomy stack at 43d5f54](https://github.com/jizhang-cmu/autonomy_stack_go2/tree/43d5f54b389b251713f0097893c30fa76c870d54) provides the local planner, terrain analysis and path follower used by the existing P9 Jazzy port. Its public Go2 repository ships FAR for goal navigation. TARE is a separate upstream project.
- Calibrated P9 supplies `/registered_scan` and scan-paired body odometry on `/state_estimation`, remapped to the input TARE calls `/state_estimation_at_scan`. The map and camera_init frames coincide. P9 already applies the body extrinsic, so the local planner sensor offset is zero. Upstream `/way_point` goes straight to localPlanner, and `/path` goes straight to pathFollower.
- P9's existing pathFollower binary exports TwistStamped. The only live transport adapter translates its output to Unitree Move/StopMove. It sends stop on tracking loss, expired waypoint/path/velocity, invalid velocity and shutdown. There is no keyboard input, separate start service or P9 exploration guard. A failed clock check aborts before motion.

The image build runs the same terrain, TARE, local planner, path follower and transport on isolated synthetic room data. It checks the 12 m bootstrap, a subsequent multi-pose TARE coverage path, a local path, a Move request on a mock topic, then StopMove after loss of tracking. This tests ROS integration, not physical motion, complete coverage or return-home performance. Maps and ROS logs go to `~/p9-explore/runs/upstream-*/`.
