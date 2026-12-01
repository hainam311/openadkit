#!/usr/bin/env bash
# Stop the test drive scripts and bring the ego to STOP mode.
set -euo pipefail
c=${OAK_MAP_CTR:-autoware-map}  # container that runs the scripts
docker exec "$c" pkill -f "/opt/oak-drive/" || true
docker exec "$c" bash -c "source /opt/autoware/setup.bash; ros2 service call /api/operation_mode/change_to_stop autoware_adapi_v1_msgs/srv/ChangeOperationMode >/dev/null"
echo stopped
