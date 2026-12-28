#!/usr/bin/env bash
# Source this on the Lynx, then run rbnx build/boot/shutdown.
OUTDOOR_DEPLOY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# ROS setup scripts may read unset variables; restore shell options automatically when the function returns.
_outdoor_load_ros() {
  local -
  set +u
  unset PYTHONPATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
  source "$ROS_SETUP" && source "$DRDDS_SETUP" && source "$RSLIDAR_WS/install/setup.bash"
}
export ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
export DRDDS_SETUP="${DRDDS_SETUP:-$HOME/drdds_build_ws/install/setup.bash}"
export RSLIDAR_WS="${RSLIDAR_WS:-$HOME/rslidar_ws}"
if _outdoor_load_ros; then
  unset -f _outdoor_load_ros
else
  unset -f _outdoor_load_ros
  return 1
fi

# Keep in sync with the sync script: use the source tree from the unified workspace directly.
export ROBONIX_HOME="$OUTDOOR_DEPLOY_ROOT/.robonix"
export ROBONIX_SOURCE_PATH="$(cd "$OUTDOOR_DEPLOY_ROOT/../../../.." && pwd)"
export OUTDOOR_PACKAGES_ROOT="$ROBONIX_SOURCE_PATH"
export OUTDOOR_DEPLOY_ROOT
# The sync script saves the port, and the environment reads it on every load so old terminals do not keep using a stale port.
SCENE_WEB_PORT=50108
if [[ -f "$OUTDOOR_DEPLOY_ROOT/run/scene.port" ]]; then
  read -r SCENE_WEB_PORT < "$OUTDOOR_DEPLOY_ROOT/run/scene.port" || return 1
fi
if [[ ! "$SCENE_WEB_PORT" =~ ^[0-9]{1,5}$ ]] ||
   (( 10#$SCENE_WEB_PORT < 1 || 10#$SCENE_WEB_PORT > 65535 )); then
  echo 'SCENE_WEB_PORT must be an integer between 1 and 65535.' >&2
  return 1
fi
export SCENE_WEB_PORT
export PATH="$OUTDOOR_DEPLOY_ROOT/bin:$OUTDOOR_DEPLOY_ROOT/.venv/bin:$HOME/.cargo/bin:$HOME/.local/bin:$PATH"
# rbnx looks in ~/.cargo/bin first by default; explicitly point to the codegen built for this deployment.
export ROBONIX_CODEGEN_BIN="$OUTDOOR_DEPLOY_ROOT/bin/robonix-codegen"
export PYTHONPATH="$ROBONIX_SOURCE_PATH/services/mapping_outdoor:$ROBONIX_SOURCE_PATH/services/navigation_outdoor:$ROBONIX_SOURCE_PATH/services/localization_outdoor:$ROBONIX_SOURCE_PATH/system/scene:$ROBONIX_SOURCE_PATH/pylib/robonix-api:${PYTHONPATH:-}"
export ROS_DOMAIN_ID=80 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROBONIX_ATLAS=127.0.0.1:51551
export LYNX_PYTHON="$OUTDOOR_DEPLOY_ROOT/.venv/bin/python"
export G70_PYTHON="$LYNX_PYTHON" WIT_PYTHON="$LYNX_PYTHON"
export LOCALIZATION_PYTHON="$LYNX_PYTHON" OUTDOOR_SERVICE_PYTHON="$LYNX_PYTHON"
export OUTDOOR_MAP_PYTHON="$LYNX_PYTHON" RBNX_CODEGEN_PYTHON="$LYNX_PYTHON"
export ROBONIX_DRIVER_INIT_TIMEOUT_S=180 OPENBLAS_NUM_THREADS=1
mkdir -p "$OUTDOOR_DEPLOY_ROOT/run"
if [[ -f "$OUTDOOR_DEPLOY_ROOT/config/secrets.json" ]]; then
  _outdoor_secrets="$("$LYNX_PYTHON" - "$OUTDOOR_DEPLOY_ROOT/config/secrets.json" <<'PY'
import json,os,shlex,sys
p=sys.argv[1]
if os.stat(p).st_mode&0o077:raise SystemExit('config/secrets.json must have mode 600')
v=json.load(open(p))
for key,value in v.items():
    if key!='NTRIP_PASSWORD' or not isinstance(value,str):raise SystemExit('Unsupported secret key/type')
    print('export '+key+'='+shlex.quote(value))
PY
)" || return 1
  eval "$_outdoor_secrets"
  unset _outdoor_secrets
fi
