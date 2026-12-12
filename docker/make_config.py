#!/usr/bin/env python3
"""Copy an upstream ELite config, turn off the Open3D windows (no display in Docker) and
override settings.  usage: make_config.py <src.yaml> <dst.yaml> [section.key=json_value ...]"""
import sys
import json
import yaml

src, dst, *overrides = sys.argv[1:]
with open(src) as f:
    cfg = yaml.safe_load(f)
for k in ("viz_cleaned_session_map", "viz_static_dynamic_map"):
    cfg["dynamic_object_removal"][k] = False
for ov in overrides:
    key, val = ov.split("=", 1)
    sec, name = key.split(".")
    if val == "__delete__":
        cfg[sec].pop(name, None)
    else:
        cfg[sec][name] = json.loads(val)
with open(dst, "w") as f:
    yaml.safe_dump(cfg, f, sort_keys=False)
