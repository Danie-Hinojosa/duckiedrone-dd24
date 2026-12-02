#!/usr/bin/env python3
"""Summarise the position-hold flights in logs/flights/ for the report.

Finds the flights that actually held position (a hold phase with the markers in
view), tells L1 from PD by whether the L1 adaptive term sigma was ever used,
computes per-flight hold metrics, and prints a per-mode summary plus a figure.

The hold metric is the planar dispersion of the position estimate about its own
mean during the hold: how tightly the aircraft kept its position. The estimate's
own noise is below a millimetre (measured static), so this is real motion, not
sensor noise. It is a precision measure; absolute accuracy against a surveyed
reference needs the motion-capture system and is not claimed here.

    python3 tools/flight/analyze_hold_flights.py [--since YYYYMMDD] [--fig out.pdf]
"""
import argparse
import csv
import glob
import math
import os
import statistics as st


def fl(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float("nan")


def analyse(path):
    rows = list(csv.DictReader(open(path)))
    if not rows or "px" not in rows[0]:
        return None
    hold = [r for r in rows if r["phase"] == "hold"]
    seen = [r for r in hold if r.get("px") not in (None, "", "nan")
            and fl(r["px"]) == fl(r["px"])]
    if len(seen) < 150:          # ~3 s of held, tag-tracked flight
        return None
    px = [fl(r["px"]) for r in seen]
    py = [fl(r["py"]) for r in seen]
    mx, my = sum(px) / len(px), sum(py) / len(py)
    err = [math.hypot(a - mx, b - my) for a, b in zip(px, py)]
    rms = math.sqrt(sum(e * e for e in err) / len(err))

    def col(name):
        return [fl(r[name]) for r in seen if r.get(name) not in (None, "", "nan")]
    sig = [abs(v) for v in col("sigma_x") + col("sigma_y")]
    mode = "L1" if (sig and max(sig) > 0.01) else "PD"

    alt = [fl(r["h"]) for r in hold]
    vz = [abs(fl(r["vz"])) for r in rows if r["vz"] not in ("", "nan")]
    dur = fl(seen[-1]["t"]) - fl(seen[0]["t"])
    return {
        "file": os.path.basename(path), "mode": mode,
        "hold_s": dur, "n": len(hold), "seen_frac": len(seen) / len(hold),
        "alt_mean": sum(alt) / len(alt), "alt_sd": st.pstdev(alt) if len(alt) > 1 else 0.0,
        "rms_cm": rms * 100, "max_cm": max(err) * 100,
        "vz_max": max(vz) if vz else float("nan"),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", default="logs/flights")
    ap.add_argument("--since", default="", help="only files named after this YYYYMMDD")
    ap.add_argument("--fig", default="tools/flight/hold_compare.pdf")
    args = ap.parse_args()

    flights = []
    for p in sorted(glob.glob(os.path.join(args.dir, "*.csv"))):
        if args.since and args.since not in os.path.basename(p):
            # filename is hover_test_YYYYMMDD_HHMMSS.csv; keep those >= since
            base = os.path.basename(p).split("_")
            if len(base) > 2 and base[2] < args.since:
                continue
        f = analyse(p)
        if f:
            flights.append(f)

    if not flights:
        print("no position-hold flights found")
        return

    hdr = f"{'file':34} {'mode':4} {'hold s':>6} {'tags%':>6} {'alt m':>6} {'RMS cm':>7} {'max cm':>7} {'vz max':>7}"
    print(hdr)
    print("-" * len(hdr))
    for f in flights:
        print(f"{f['file']:34} {f['mode']:4} {f['hold_s']:6.1f} {f['seen_frac']*100:6.0f} "
              f"{f['alt_mean']:6.2f} {f['rms_cm']:7.1f} {f['max_cm']:7.1f} {f['vz_max']:7.2f}")

    print("\nper mode (mean +/- sd over flights):")
    for mode in ("L1", "PD"):
        fs = [f for f in flights if f["mode"] == mode]
        if not fs:
            print(f"  {mode}: (none yet)")
            continue
        rms = [f["rms_cm"] for f in fs]
        mx = [f["max_cm"] for f in fs]
        sd = (f"{st.stdev(rms):.1f}" if len(rms) > 1 else "--")
        print(f"  {mode}: n={len(fs)}  RMS {st.mean(rms):.1f} +/- {sd} cm  "
              f"max excursion {st.mean(mx):.1f} cm (worst {max(mx):.1f})")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        plt.rcParams.update({"font.family": "serif", "font.size": 9})
        fig, ax = plt.subplots(figsize=(3.4, 2.6))
        colors = {"L1": "#1f6fb4", "PD": "#c0392b"}
        for i, mode in enumerate(("PD", "L1")):
            fs = [f for f in flights if f["mode"] == mode]
            if not fs:
                continue
            xs = [i + (j - (len(fs) - 1) / 2) * 0.06 for j in range(len(fs))]
            rms = [f["rms_cm"] for f in fs]
            ax.scatter(xs, rms, color=colors[mode], s=28, zorder=3, label=f"{mode} (n={len(fs)})")
            if len(rms) > 1:
                ax.errorbar(i, st.mean(rms), yerr=st.stdev(rms), color=colors[mode],
                            fmt="_", markersize=22, capsize=5, lw=1.5, zorder=2)
            else:
                ax.scatter([i], [st.mean(rms)], color=colors[mode], marker="_", s=400, zorder=2)
        ax.set_xticks([0, 1]); ax.set_xticklabels(["PD baseline", "PD + $\\mathcal{L}_1$"])
        ax.set_ylabel("hold dispersion, RMS [cm]")
        ax.set_ylim(bottom=0)
        ax.grid(axis="y", alpha=0.3)
        ax.legend(frameon=False, fontsize=8)
        fig.tight_layout()
        fig.savefig(args.fig)
        print(f"\nwrote {args.fig}")
    except ImportError:
        print("\n(matplotlib not available: skipped the figure)")


if __name__ == "__main__":
    main()
