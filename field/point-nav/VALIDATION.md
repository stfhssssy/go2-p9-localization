# Validation, 2026-12-02

This field entry has not been run against the robot. At the time of preparation, SSH to `caffeine` reported an expired account. No motion commands, container restarts or sensor changes were sent during this work.

- 17 launcher regression tests: shared profile and radians/degrees conversion, invalid limits, concurrent-stack refusal, manifest/container identity, payload/profile tampering, read-only default and explicit motion selection.
- 14 motion-contract regression tests: 0.5/0.8 caps, StopMove acknowledgement, fresh data after arm, goal replacement, stale commands, telemetry loss, 0.6-second operator-input expiry, competing controller, and FAR shifted-goal rejection.
- Shell syntax and no-Docker `--help` checked.
- Historical overlay files compared byte-for-byte with the 2026-11-13 deployed point-navigation snapshot. `provenance.json` records source digests.

The new field bridge changes only the forward limit ceiling from 0.5 to 0.8 in its private policy copy; the original exploration policy remains unchanged. Speed remains a ceiling, not a minimum commanded velocity. All route and motion refusal conditions remain enabled.

The earlier real-hardware failures are not claimed fixed: FAR can still refuse a moved goal, and loss of paired mapping output can still stop navigation. Use `plan doctor` plus the attended-control terminal to locate a fresh failure. Continuous recording of requests and robot response would be needed to establish a physical minimum effective speed.
