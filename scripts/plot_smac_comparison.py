from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

root = Path("results/smac_comparison")

for directory in sorted(root.iterdir()):

    if not directory.is_dir():
        continue

    fig, ax = plt.subplots(figsize=(9, 7))

    for planner in ["Hybrid", "Smac"]:

        file = directory / f"{planner}_1.csv"

        if not file.exists():
            continue

        data = np.atleast_1d(
            np.genfromtxt(
                file,
                delimiter=",",
                names=True
            )
        )

        ax.plot(
            data["x"],
            data["y"],
            linewidth=2,
            label=planner
        )

        ax.scatter(
            data["x"][-1],
            data["y"][-1],
            marker="x"
        )

    poses = np.atleast_1d(
        np.genfromtxt(
            directory / "poses.csv",
            delimiter=",",
            names=True,
            dtype=None,
            encoding="utf-8"
        )
    )

    for p in poses:

        ax.scatter(p["x"], p["y"])

        ax.annotate(
            p["type"],
            (p["x"], p["y"])
        )

    ax.set_aspect("equal")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_title("Custom Hybrid A* vs Nav2 Smac")
    ax.grid(alpha=0.3)
    ax.legend()

    fig.savefig(
        directory / "comparison.png",
        dpi=180,
        bbox_inches="tight"
    )

    plt.close(fig)