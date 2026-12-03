
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt

ROOT = Path("results/hybrid_astar")

scenarios = [
    "detour_lambda0",
    "detour_lambda8",
    "reverse_parking"
]

fig, axes = plt.subplots(
    1, 3,
    figsize=(18, 6),
    constrained_layout=True
)

for ax, name in zip(axes, scenarios):

    grid = np.genfromtxt(
        ROOT / f"{name}_map.csv",
        delimiter=",",
        names=True
    )

    path = np.genfromtxt(
        ROOT / f"{name}_path.csv",
        delimiter=",",
        names=True
    )

    path = np.atleast_1d(path)

    xs = np.unique(grid["x"])
    ys = np.unique(grid["y"])

    resolution = xs[1] - xs[0]

    costs = grid["cost"].reshape(
        len(ys),
        len(xs)
    )

    ax.imshow(
        costs,
        origin="lower",
        extent=[
            xs.min() - resolution / 2,
            xs.max() + resolution / 2,
            ys.min() - resolution / 2,
            ys.max() + resolution / 2
        ],
        cmap="Greys",
        vmin=0,
        vmax=255
    )

    if path.size:

        ax.plot(
            path["x"],
            path["y"],
            color="tab:blue",
            linewidth=1.8,
            label="Hybrid A*"
        )

        # 标记倒车轨迹
        reverse = path["direction"] < 0

        ax.scatter(
            path["x"][reverse],
            path["y"][reverse],
            s=5,
            color="tab:orange",
            label="Reverse"
        )

        ax.scatter(
            path["x"][0],
            path["y"][0],
            color="green",
            s=50,
            label="Start"
        )

        ax.scatter(
            path["x"][-1],
            path["y"][-1],
            color="red",
            s=50,
            label="Reached pose"
        )

        # 显示车辆朝向
        indices = np.arange(
            0, len(path), 14
        )

        ax.quiver(
            path["x"][indices],
            path["y"][indices],
            np.cos(path["yaw"][indices]),
            np.sin(path["yaw"][indices]),
            angles="xy",
            scale_units="xy",
            scale=3
        )

    ax.set_title(name)
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_aspect("equal")
    ax.legend(loc="best")

fig.savefig(
    ROOT / "hybrid_comparison.png",
    dpi=200
)

print("Saved:", ROOT / "hybrid_comparison.png")

plt.close(fig)
