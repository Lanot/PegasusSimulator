# Local Isaac Sim 6.x migration

This guide covers the local Pegasus Simulator migration to the Isaac Sim 6.x API family, including the original 6.0.1 migration and the current 6.2.0 installation. It is not a guarantee that every Isaac Sim 6.x release has been validated. Repeat the runtime checks below when changing simulator versions.

## Migration baseline

The migration is based on https://github.com/PegasusSimulator/PegasusSimulator/pull/144 and the iftahnaf/PegasusSimulator main reference at `fcb99c0`. Python and extension manifest changes were originally applied to the local Isaac Sim 6.0.1 development branch, retaining the existing optimized assets and `params.py` mappings. No upstream commits were merged or local commits created as part of that original migration.

The current local branch is `dev_6.0.1_custom`. Its historical name does not restrict this guide to Isaac Sim 6.0.1.

## API and lifecycle changes

The migration includes:

- `SimulationManager` / `RenderingManager` lifecycle callbacks.
- Experimental `RigidPrim` and `Articulation` wrappers in place of `dynamic_control`.
- Updated camera, ROS and people imports.
- Migrated standalone examples.

Additional local fixes:

- `load_environment` passes `force_clear` by keyword.
- Vehicle attitude is read from the same physics pose as position and velocity to avoid stale USD transforms under Fabric.

The extension manifest at `extensions/pegasus.simulator/config/extension.toml` currently declares version `6.2.0`. This is extension metadata; it does not establish compatibility with every Isaac Sim 6.x release.

## Select an Isaac Sim 6.x installation

Set `ISAACSIM_PATH` to the simulator installation being tested and `PEGASUS_SIMULATOR_DIR` to this checkout. For the current local setup:

```bash
export ISAACSIM_PATH="$HOME/sim/IsaacSim-6.2.0"
export PEGASUS_SIMULATOR_DIR="$HOME/sim/IsaacSim-Extensions/PegasusSimulator"
```

When testing another Isaac Sim 6.x release, change `ISAACSIM_PATH` to its installation directory. Use that installation's bundled `python.sh` for the smoke test.

## Check locally

Save your open scene and restart Isaac Sim to clear previously loaded modules. Enable Pegasus Simulator in Extensions. Confirm its displayed version matches the local extension manifest, currently `6.2.0`; the simulator version and extension version are separate values.

Run the separate headless smoke test, which does not launch PX4 or ArduPilot:

```bash
"${ISAACSIM_PATH}/python.sh" \
  "${PEGASUS_SIMULATOR_DIR}/tools/smoke_isaacsim_6.py"
```

It checks extension enablement, ArduPilot configuration import, drone spawning and falling, upward force application, torque API access, and stop/start recreation of physics handles. Successful output ends with `PEGASUS_SMOKE_PASS`. The test exits nonzero on failure. It uses an empty scene without a floor, so falling below zero is expected.

Run this test again for each target Isaac Sim 6.x version. Updating this guide or the manifest does not replace runtime validation.

## ROS 2 and remaining validation

ROS 2 requires a correctly initialized ROS runtime. The original startup test reported missing `rclpy` and `libament_index_cpp.so`; this is a historical result, not a diagnosis of the current installation. Pegasus can run without that optional backend.

The smoke test does not verify ArduPilot SITL connectivity, motor mapping, controlled hover, or flight over the garden. People animation and camera/LiDAR behavior require separate runtime checks. Validate the required PX4/ArduPilot, ROS 2 and sensor workflows on the selected simulator version before using it as the working baseline.
