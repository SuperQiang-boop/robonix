#!/usr/bin/env bash
# Unitree G1 deployment — boot entry point.
#
# Usage:
#   bash start.sh --cad-teb --wifi --laptop --no-motion  # Laptop Robonix, NX SDK, RK planner
#   bash start.sh --cad-teb --wifi --nx-core --no-motion  # NX core, laptop Scene
#   bash start.sh --cad-teb       # 5l_lab, planning only, no motor providers
#   bash start.sh                  # boot with full manifest
#   bash start.sh --no-motion      # boot without motion (first-time safety)
#   bash start.sh --no-scene      # check mapping without Scene inference
#   bash start.sh --icp            # use RTAB-Map odometry for comparison
#   bash start.sh -v               # verbose boot output
#
set -euo pipefail

DIR="$(cd "$(dirname "$0")" && pwd)"
if [[ " $* " == *" --cad-teb "* ]]; then
  exec bash "$DIR/cad_teb/scripts/unified.sh" "$@"
fi
MANIFEST="$DIR/robonix_manifest.yaml"
ICP=false
NO_MOTION=false
NO_SCENE=false

# Parse arguments
while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-scene)
      NO_SCENE=true
      shift
      ;;
    --no-motion)
      NO_MOTION=true
      shift
      ;;
    --icp)
      ICP=true
      shift
      ;;
    -v|--verbose)
      shift
      ;;
    *)
      echo "Unknown option: $1"
      exit 1
      ;;
  esac
done

# Keep relative paths anchored at the deployment and leave its manifest untouched.
if $ICP || $NO_MOTION || $NO_SCENE; then
  MANIFEST=$(/usr/bin/python3 - "$MANIFEST" "$ICP" "$NO_MOTION" "$NO_SCENE" <<'PY'
from pathlib import Path
import sys
import tempfile
import yaml

source = Path(sys.argv[1])
icp, no_motion, no_scene = (arg == "true" for arg in sys.argv[2:])
custom = source.with_name("robonix_manifest.no-motion.yaml")
if no_motion and custom.is_file():
    source = custom
manifest = yaml.safe_load(source.read_text())
if no_scene:
    manifest["system"].pop("scene", None)
    manifest["service"] = [s for s in manifest["service"] if s["name"] != "scene"]
    manifest["env"].pop("G1_LIDAR_CPUSET", None)
    manifest["env"].pop("ROBONIX_SCENE_CPUSET", None)
if icp:
    manifest["primitive"] = [p for p in manifest["primitive"] if p["name"] != "g1_lio_odom"]
configs = {p["name"]: p["config"] for group in ("primitive", "service")
           for p in manifest[group] if "config" in p}
if no_motion:
    manifest["env"].update(G1_ALLOW_MOTION="false", G1_ARM_ACTIONS_ENABLED="false")
    configs["g1_chassis"]["allow_motion"] = False
    configs["g1_arm"]["allow_actions"] = False
if icp:
    mapping = configs["mapping"]
    mapping["rtabmap_inputs"].remove("odom")
    del mapping["sensor_providers"]["odom"]
    configs["nav2"]["provider_ids"]["odom"] = "g1_chassis"
    configs["nav2"].setdefault("topic_remap", {})["odom"] = "/rtabmap/odom"

suffix = ("-no-motion" if no_motion else "") + ("-no-scene" if no_scene else "")
target = source.with_name(f".g1-boot-{'icp' if icp else 'lio'}{suffix}.yaml")
with tempfile.NamedTemporaryFile(mode="w", dir=source.parent, delete=False) as out:
    yaml.safe_dump(manifest, out, sort_keys=False, allow_unicode=True)
Path(out.name).replace(target)
print(target)
PY
)
fi

echo "[g1] booting from $MANIFEST..."
exec rbnx boot -f "$MANIFEST"
