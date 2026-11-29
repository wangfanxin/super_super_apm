#!/usr/bin/env python3
"""Fail if planner_source_super.py reads an argparse attribute it never defines.

The thin layer is one 1.3 kLOC file whose switches were pruned repeatedly; a leftover `args.foo`
after `--foo` is deleted only explodes at runtime (AttributeError in the 100 Hz timer, which ends
the mission on the pad).  This checker catches that at gate time.
"""
import io, os, re, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
P = os.path.join(ROOT, "bridge_nodes", "thin", "planner_source_super.py")
s = io.open(P, encoding="utf-8").read()
dests = {d.replace("-", "_") for d in re.findall(r'ap\.add_argument\("--([a-z0-9-]+)"', s)}
used = set(re.findall(r"args\.([a-z_][a-z0-9_]*)", s))
missing = sorted(u for u in used if u not in dests)
if missing:
    print("FAIL: planner_source_super.py reads undefined argparse attributes: %s" % ", ".join(missing))
    sys.exit(1)
print("OK: thin-layer args consistent (%d defined, %d used)" % (len(dests), len(used)))
