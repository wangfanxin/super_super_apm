#!/usr/bin/env python3
"""derive_envelope.py -- ONE rule for every speed: similarity (time) scaling of the 1.35 m/s baseline.

Owner requirement (2026-12-01): changing the flight speed must not need a new hand-tuned parameter set;
one method should adapt to many speeds / maps.

METHOD.  The 1.35 m/s baseline is a time-scaled trajectory: compressing time by lambda (>1 = faster)
scales  velocity by lambda, acceleration by lambda^2 and jerk by lambda^3, while the PATH SHAPE and all
controller gains stay the same.  So for any target speed v:

    lambda   = v / v0
    max_vel  = lambda * v0            = v
    max_acc  = lambda^2 * a0
    max_jerk = lambda^3 * j0
    corner   = lambda * c0            (corner speed scales with v, it is NOT lowered per-unit-distance)
    ff bounds: vel=v, acc=max_acc, slew=max_jerk   (the bridge clamps are the plan's own limits, cfg_envelope)

FEASIBILITY.  The airframe can only pull g*tan(ATC_ANGLE_MAX): with 55 deg that is 14.0 m/s^2.  Requiring
a design margin `--tilt-margin` (default 0.85, i.e. plan at <=85 % of the tilt limit) gives

    lambda_max = sqrt(tilt_margin * g*tan(bank) / a0)

  v0=1.35, a0=6, bank=55deg, margin 0.85 -> lambda_max 1.408 -> v_max 1.90 m/s.
  So 2.0 m/s (lambda 1.48, a=13.2 m/s^2 = 94 % of the tilt limit) is NOT inside the similarity envelope with the
  current bank limit and map geometry, and 4.0 m/s (lambda 2.96, a=52.6) is far outside.  That is a
  capability/geometry statement, not a tuning problem.

USAGE
  python3 scripts/derive_envelope.py --v 2.0                 # print lambda + envelope + verdict
  python3 scripts/derive_envelope.py --v 2.0 --write NAME    # write planner yaml names into both config dirs
"""
import argparse
import io
import math
import os
import re

V0, A0, J0, C0 = 1.35, 6.0, 15.0, 0.45
BANK_DEG = 55.0
G = 9.81
BASELINE = "hku_super/super_planner/config/super_planner_hex_hs_cache_c30b.yaml"
CONFIG_DIRS = ("hku_super/super_planner/config", "hku_super/config")


def envelope(v):
    lam = v / V0
    return {"v": v, "lambda": lam, "max_vel": lam * V0, "max_acc": lam ** 2 * A0,
            "max_jerk": lam ** 3 * J0, "corner": lam * C0}




def write_parm(v, name, lam):
    """One method for the CLOSED LOOP too: time-scale the controller with the same lambda.

    Frequency-scaling of a PID when time is compressed by lambda (tau -> tau/lambda):
        Kp -> lambda*Kp, Ki -> lambda^2*Ki, Kd -> Kd/lambda.
    The baseline flight parm (bench5_vert_agile) already carries PSC_NE_POS_P 3.0 / PSC_NE_VEL_P 4.5 /
    PSC_NE_VEL_I 1.3 / PSC_NE_JERK 130 / ATC_ANG_*_P 10 / ATC_RAT_*_P 0.16 / _I 0.16 / _D 0.005.
    """
    import math
    base = "fcu_interface/params/guided_limits_bench5_vert_agile.parm"
    txt = io.open(base, encoding="utf-8").read()
    lines = ["", "# ===== DERIVED by scripts/derive_envelope.py --v %.4f (lambda %.4f): ONE-rule loop time scaling =====" % (v, lam),
             "# PID frequency scaling: Kp*lambda, Ki*lambda^2, Kd/lambda; limits scale with the same lambda.",
             "PSC_NE_POS_P %.3f" % (3.0 * lam),
             "PSC_NE_VEL_P %.3f" % (4.5 * lam),
             "PSC_NE_VEL_I %.3f" % (1.3 * lam * lam),
             "PSC_NE_JERK %.2f" % (130.0 * lam ** 3),
             "ATC_ANG_RLL_P %.3f" % (10.0 * lam),
             "ATC_ANG_PIT_P %.3f" % (10.0 * lam),
             "ATC_RAT_RLL_P %.4f" % (0.16 * lam),
             "ATC_RAT_RLL_I %.4f" % (0.16 * lam * lam),
             "ATC_RAT_RLL_D %.4f" % (0.005 / lam),
             "ATC_RAT_PIT_P %.4f" % (0.16 * lam),
             "ATC_RAT_PIT_I %.4f" % (0.16 * lam * lam),
             "ATC_RAT_PIT_D %.4f" % (0.005 / lam),
             ""]
    out = txt.rstrip("\n") + "\n" + "\n".join(lines)
    path = "fcu_interface/params/%s.parm" % name
    io.open(path, "w", encoding="utf-8", newline="\n").write(out)
    return path

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--v", type=float, required=True, help="target cruise speed [m/s]")
    ap.add_argument("--shell-only", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--write", default="", help="config basename to write (without .yaml)")
    ap.add_argument("--write-parm", action="store_true", help="also write the one-rule loop-scaled flight parm")
    ap.add_argument("--shell", action="store_true",
                    help="print shell exports (SUPER_CONFIG/CORNER_SPEED/BRIDGE_ARGS/TARGET_V) and write the config")
    ap.add_argument("--tilt-margin", type=float, default=0.85)
    ap.add_argument("--bank", type=float, default=BANK_DEG)
    a = ap.parse_args()
    e = envelope(a.v)
    tilt = G * math.tan(math.radians(a.bank))
    lam_max = math.sqrt(a.tilt_margin * tilt / A0)
    ok = e["lambda"] <= lam_max + 1e-9
    _quiet = a.shell or getattr(a, "shell_only", False)
    if not _quiet:
        print("target v            : %.3f m/s  (lambda = %.4f)" % (a.v, e["lambda"]))
    if not _quiet:
        print("derived max_vel     : %.3f m/s" % e["max_vel"])
    if not _quiet:
        print("derived max_acc     : %.3f m/s^2  (%.1f %% of g*tan%.0f = %.1f)"
              % (e["max_acc"], 100.0 * e["max_acc"] / tilt, a.bank, tilt))
    if not _quiet:
        print("derived max_jerk    : %.3f m/s^3" % e["max_jerk"])
    if not _quiet:
        print("derived corner speed: %.3f m/s" % e["corner"])
    if not _quiet:
        print("ff bounds (bridge)  : --ff-vel-max %.3f --ff-acc-max %.3f --ff-acc-slew %.3f"
              % (e["max_vel"], e["max_acc"], e["max_jerk"]))
    if not _quiet:
        print("similarity envelope : lambda<=%.3f -> v<=%.3f m/s at margin %.2f  => %s"
              % (lam_max, lam_max * V0, a.tilt_margin, "FEASIBLE" if ok else "OUTSIDE (needs capability/geometry change)"))
    if not ok and not _quiet:
        need = (e["max_acc"] / (a.tilt_margin * tilt))
        need_bank = math.degrees(math.atan(e["max_acc"] / (a.tilt_margin * G)))
        print("  to fly this speed by similarity alone you would need bank >= %.1f deg (acc %.1f m/s^2)" % (need_bank, e["max_acc"]))
        print("  or a map with larger corner radii (R >= v^2/a_cap), see PLAN-135-FRAMEWORK section 12")
    parm = None
    if a.write_parm or a.shell:
        parm = write_parm(a.v, "derived_tv%03d" % int(round(a.v * 100)), e["lambda"])
    if a.shell:
        name = "super_planner_hex_hs_cache_c30b_tv%03d" % int(round(a.v * 100))
        a.write = name
        print("export TARGET_V=%.4f" % a.v)
        print("export SUPER_CONFIG=%s.yaml" % name)
        print("export CORNER_SPEED=%.4f" % e["corner"])
        # THE THIN-LAYER REFERENCE CAP: fly_hex.sh defaults REF_MAX_MPS to 1.35, which silently
        # capped EVERY earlier speed experiment at the 1.35 m/s reference while the planner was
        # scaled above it -- that mismatch (fast plan, slow reference) is what the speed tests were
        # actually measuring.  With the one-rule derivation the cap is simply the target speed.
        print("export REF_MAX_MPS=%.4f" % a.v)
        print('export BRIDGE_ARGS="--ff-acc-max %.4f --ff-vel-max %.4f --ff-acc-slew %.4f"'
              % (e["max_acc"], e["max_vel"], e["max_jerk"]))
        if parm:
            print("export EXTRA_PARMS=$PWD/%s" % parm)
    if a.write:
        assert "c30b" in BASELINE
        src = io.open(BASELINE, encoding="utf-8").read()
        out = src
        out = re.sub(r"(max_vel:\s*)[0-9.]+", r"\g<1>%.4f" % e["max_vel"], out, count=1)
        out = re.sub(r"(max_acc:\s*)[0-9.]+", r"\g<1>%.4f" % e["max_acc"], out, count=1)
        out = re.sub(r"(max_jerk:\s*)[0-9.]+", r"\g<1>%.4f" % e["max_jerk"], out, count=1)
        for d in CONFIG_DIRS:
            p = os.path.join(d, a.write + ".yaml")
            io.open(p, "w", encoding="utf-8", newline="\n").write(out)
            if not _quiet:
                print("wrote", p)
    return 0 if ok else 2


if __name__ == "__main__":
    raise SystemExit(main())
