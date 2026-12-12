#!/usr/bin/env bash
# Headless ELite demo: two sessions through MapZipper -> MapRemover -> MapUpdater.
#   DEMO_MODE=auto (default): parkinglot if data/parkinglot/01 and 02 exist, else synthetic
#   DEMO_MODE=parkinglot | synthetic
set -eo pipefail
cd /opt/ELite
MODE=${DEMO_MODE:-auto}
PL=data/parkinglot
if [ "$MODE" = auto ]; then
  if [ -f $PL/01/poses.txt ] && [ -f $PL/02/poses.txt ]; then MODE=parkinglot; else MODE=synthetic; fi
fi
echo "[demo] mode: $MODE"
CFG=/tmp/elite_cfg; mkdir -p $CFG
start=$(date +%s)

if [ "$MODE" = parkinglot ]; then
  rm -rf $PL/01/outputs $PL/02/outputs
  python3 docker/make_config.py config/parkinglot_first.yaml $CFG/first.yaml
  python3 docker/make_config.py config/parkinglot.yaml $CFG/second.yaml
  echo "[demo] session 01 ($(ls $PL/01/Scans | wc -l) scans)"; python3 run_elite.py $CFG/first.yaml
  echo "[demo] session 02 ($(ls $PL/02/Scans | wc -l) scans)"; python3 run_elite.py $CFG/second.yaml
  python3 - <<'EOF'
import numpy as np, open3d as o3d, os
ok = True
for s in ("01", "02"):
    o = f"data/parkinglot/{s}/outputs"
    st = len(o3d.io.read_point_cloud(f"{o}/static_points.pcd").points)
    dy = len(o3d.io.read_point_cloud(f"{o}/dynamic_points.pcd").points)
    L = len(o3d.io.read_point_cloud(f"{o}/lifelong_map.pcd").points)
    e = np.load(f"{o}/global_ephemerality.npy")
    print(f"[demo] session {s}: static {st} / dynamic {dy} pts ({100*dy/max(st+dy,1):.1f}% dynamic); "
          f"lifelong map {L} pts, eph_g mean {e.mean():.3f}")
    ok &= L > 0 and dy > 0 and len(e) == L
i = np.loadtxt("data/parkinglot/02/outputs/init_transform.txt").reshape(-1, 3, 4)[:, :, 3]
r = np.loadtxt("data/parkinglot/02/outputs/rev_final_transform.txt").reshape(-1, 3, 4)[:, :, 3]
print(f"[demo] session 02 alignment: mean correction of poses vs init_transform {np.linalg.norm(r-i,axis=1).mean():.3f} m")
print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
raise SystemExit(0 if ok else 1)
EOF
else
  D=data/synthetic
  rm -rf $D; mkdir -p $D
  echo "[demo] generating synthetic sessions in $D"
  INIT=$(python3 docker/synthetic_sessions.py generate $D | python3 -c "import sys,json;print(json.dumps(json.load(sys.stdin)['init_transform']))")
  set_paths() { echo "settings.scans_dir=\"$D/$1/Scans\"" "settings.poses_file=\"$D/$1/poses.txt\"" "settings.output_dir=\"$D/$1/outputs\""; }
  python3 docker/make_config.py config/parkinglot_first.yaml $CFG/first.yaml $(set_paths 01) settings.prev_output_dir=__delete__
  python3 docker/make_config.py config/parkinglot.yaml $CFG/second.yaml $(set_paths 02) \
      settings.prev_output_dir="\"$D/01/outputs\"" "alignment.init_transform=$INIT"
  echo "[demo] session 01: ELite first session"; python3 run_elite.py $CFG/first.yaml
  echo "[demo] session 02: ELite update";        python3 run_elite.py $CFG/second.yaml
  python3 docker/synthetic_sessions.py evaluate $D || rc=$?
fi
echo "[demo] total time $(( $(date +%s) - start )) s"
exit ${rc:-0}
