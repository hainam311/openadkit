#!/usr/bin/env bash
# Start the continuous test drive in a running planning-simulation:
# all traffic lights green, virtual traffic lights approved, and the lap loop
# (manual phase: park / forward / reverse / left / right, then the AUTO tour).
# Scripts are copied into the autoware-map container under /opt/oak-drive.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
c=${OAK_MAP_CTR:-autoware-map}  # container that runs the scripts
map=/autoware_map/lanelet2_map.osm
legs=(
  "144,114,134,136,126,120,118,143:106"
  "124,127,135,133,125,121,115,9232,119,9428:137"
)

docker exec -u 0 "$c" mkdir -p /opt/oak-drive
docker exec -u 0 "$c" chmod 777 /opt/oak-drive
for f in "$here"/*.py; do docker cp "$f" "$c":/opt/oak-drive/; done
docker exec "$c" pkill -f "/opt/oak-drive/" || true

run() {  # run <log> <script> [args...] detached in the container
  local log=$1; shift
  docker exec -d -w /opt/oak-drive "$c" bash -c \
    "source /opt/autoware/setup.bash; exec python3 /opt/oak-drive/$* > /opt/oak-drive/$log 2>&1"
}
run all_green.log all_green.py "$map"
run vtl_approve.log vtl_approve.py
run loop_drive.log loop_drive.py "$map" 137 0.6 "${legs[@]}"
echo "started; follow with: docker exec $c tail -f /opt/oak-drive/loop_drive.log"
