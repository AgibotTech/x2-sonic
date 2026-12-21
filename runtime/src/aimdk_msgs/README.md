# aimdk_msgs for SONIC X2

This package contains 23 messages and 3 services used by SONIC, including their
transitive dependencies. Its only external interface dependency is
`builtin_interfaces`. [AIMDK_MSGS.lock.json](../../AIMDK_MSGS.lock.json) records
SDK and interface commits for AimDK `dev-v1.2.0` and separately records the
origin and hashes of the Planner extensions. The package version `1.0.0`
identifies this runtime release, not the upstream SDK version.

`McLocomotionVelocity` and the single shared `MessageHeader` use the locked AimDK
definitions; their fields match the `x2-locomotion` references. `McSonicPoseRef`
and `SetGait` come from the `x2-locomotion` `0.1.0-dev` snapshot, not the locked
AimDK interface commit. Licensing for those two extensions is pending the
rights holder's decision; this package does not grant a license for them.

The same source package builds the x86_64 and aarch64 bindings. There is no
automatic fallback to an old SDK prebuilt package. Build it with
`../../scripts/build_aimdk_msgs.sh --output /absolute/path/to/new-prefix`.

To verify the source subset, check out the SDK and its interface submodule
at the locked commits, run the SDK's `src/aimdk_msgs/tools/distribute_proto.sh`,
then run `../../tools/aimdk.py --sdk-root /path/to/aimdk --check`.
Without `--locomotion-root`, the tool checks the vendored Planner extensions
against the lock and `--write` restores only the SDK files. Pass
`--locomotion-root /path/to/x2-locomotion` to also check the original extension
files or restore them with `--write`. The runtime build checks the complete
vendored subset without requiring either source checkout.

`HandTouchSensorData` in this version uses `uint16[]` fields. The older runtime
used fixed-size `uint8` arrays. Both endpoints and the robot HAL must use the
matching schema; replacing only `.msg` files does not update compiled bindings.
