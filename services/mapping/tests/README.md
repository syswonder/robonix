# Tests

Run commands from `services/mapping/`, using the deployment's Python environment. Python tests require pytest and the service's Python dependencies (including NumPy, Pillow and PyYAML). Source ROS 2 Humble and any generated-interface overlay for tests importing ROS messages or launch modules.

```bash
cd "$ROBONIX_SOURCE_PATH/services/mapping"
source /opt/ros/humble/setup.bash
source rbnx-build/codegen/ros2_idl/install/setup.bash
export PYTHONPATH="$PWD/src:$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types:$(rbnx path robonix-api):${PYTHONPATH:-}"
ctest --test-dir rbnx-build/slam-graph-tool --output-on-failure
export REGIONAL_NATIVE_TEST_DIR="$PWD/rbnx-build/slam-graph-tool"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
python3 -m pytest -q tests test_rtabmap_launch.py test_tf_lookup.py
node tests/test_webui_checkpoint_refresh.js
python3 -m pytest -q tests/test_slam_checkpoints.py
node tests/test_webui_local_rebuild.js
node tests/test_webui_localization.js
```

`pytest.ini` selects this directory; `conftest.py` adds `src` to the import path. Test modules remain together because some reuse fixtures/classes from sibling tests. Commands that previously named a root-level test must now use `tests/<filename>`. Tests starting temporary HTTP servers require permission to bind localhost ports.

Build with slam_toolbox 2.6.10 before running the full suite. CTest creates the regional rebuild fixtures. For Docker builds run the Python and native commands inside the target image with the package mounted at `/mapping` and the API at `/robonix-api`. Substitute those paths for the checkout paths above. Use `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` for local ROS tests without a Zenoh router. The JavaScript tests need Node.js and can run on the host.
