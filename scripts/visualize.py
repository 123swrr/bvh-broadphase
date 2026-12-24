"""Visualize BVH benchmark curves and tree bounding-box hierarchy (top-down XZ projection)."""

import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

import matplotlib.pyplot as plt
import matplotlib.patches as patches


def plot_benchmark(csv_path: Path, out_path: Path) -> None:
    if not csv_path.exists():
        print(f"[SKIP] CSV not found: {csv_path}")
        return

    grouped = defaultdict(lambda: defaultdict(list))
    with csv_path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            dist = row["dist"]
            impl = row["impl"]
            grouped[dist][impl].append(
                {
                    "n": int(row["n"]),
                    "build_ms": float(row["build_ms"]),
                    "all_pairs_ms": float(row["all_pairs_ms"]),
                    "range_query_ms": float(row["range_query_ms"]),
                }
            )

    dists = sorted(grouped.keys())
    if not dists:
        print("[SKIP] No rows in CSV.")
        return

    fig, axes = plt.subplots(len(dists), 2, figsize=(13, 4.8 * len(dists)), squeeze=False)
    fig.suptitle("BVH Broadphase Benchmark (Release)", fontsize=14, fontweight="bold")

    for row_idx, dist in enumerate(dists):
        ax_all = axes[row_idx, 0]
        ax_rng = axes[row_idx, 1]

        for impl, items in sorted(grouped[dist].items()):
            items.sort(key=lambda x: x["n"])
            ns = [x["n"] for x in items]
            all_ms = [x["all_pairs_ms"] for x in items]
            rng_ms = [x["range_query_ms"] for x in items]
            ax_all.plot(ns, all_ms, marker="o", linewidth=2, label=impl)
            ax_rng.plot(ns, rng_ms, marker="s", linewidth=2, label=impl)

        ax_all.set_title(f"{dist.capitalize()} Scene — All-Pairs Broadphase (ms)")
        ax_all.set_xlabel("Object Count (N)")
        ax_all.set_ylabel("Time (ms)")
        ax_all.grid(True, linestyle="--", alpha=0.4)
        ax_all.legend()

        ax_rng.set_title(f"{dist.capitalize()} Scene — 2000 Range Queries (ms)")
        ax_rng.set_xlabel("Object Count (N)")
        ax_rng.set_ylabel("Time (ms)")
        ax_rng.grid(True, linestyle="--", alpha=0.4)
        ax_rng.legend()

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    print(f"[OK] Saved benchmark plot to {out_path}")


def plot_snapshot(json_path: Path, out_path: Path, max_depth: int) -> None:
    if not json_path.exists():
        print(f"[SKIP] Snapshot JSON not found: {json_path}")
        return

    with json_path.open("r", encoding="utf-8") as f:
        data = json.load(f)

    objects = data.get("objects", [])
    nodes = data.get("nodes", [])

    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_title(f"Clustered 3D Scene & BVH Hierarchy (XZ Projection, depth <= {max_depth})")
    ax.set_xlabel("X")
    ax.set_ylabel("Z")
    ax.set_aspect("equal", adjustable="box")

    # Draw objects
    for box in objects:
        x0, _, z0 = box["min"]
        x1, _, z1 = box["max"]
        ax.add_patch(
            patches.Rectangle(
                (x0, z0),
                x1 - x0,
                z1 - z0,
                linewidth=0.4,
                edgecolor="#1f77b4",
                facecolor="#1f77b4",
                alpha=0.55,
            )
        )

    # Draw BVH internal/leaf bounding boxes colored by depth
    cmap = plt.get_cmap("plasma")
    for node in nodes:
        depth = node["depth"]
        if depth > max_depth:
            continue
        x0, _, z0 = node["bounds"]["min"]
        x1, _, z1 = node["bounds"]["max"]
        color = cmap(min(depth / max(max_depth, 1), 1.0))
        lw = max(0.7, 2.2 - depth * 0.3)
        ls = "-" if node["leaf"] else "--"
        ax.add_patch(
            patches.Rectangle(
                (x0, z0),
                x1 - x0,
                z1 - z0,
                linewidth=lw,
                linestyle=ls,
                edgecolor=color,
                facecolor="none",
                alpha=0.8,
            )
        )

    ax.autoscale_view()
    ax.grid(True, linestyle=":", alpha=0.35)
    plt.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    print(f"[OK] Saved BVH snapshot plot to {out_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Visualize BVH benchmark and snapshot.")
    parser.add_argument("--results-dir", type=Path, default=Path("results"))
    parser.add_argument("--max-depth", type=int, default=4)
    args = parser.parse_args()

    out_dir = args.results_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    plot_benchmark(out_dir / "bench_results.csv", out_dir / "benchmark_curves.png")
    plot_snapshot(out_dir / "bvh_snapshot.json", out_dir / "bvh_hierarchy.png", args.max_depth)


if __name__ == "__main__":
    main()
