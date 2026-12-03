
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT = Path("results/ackermann_tracking")

scenarios = [
    "detour_lambda0",
    "detour_lambda8",
    "reverse_parking",
    "cusp",
    "offset",
    "blocked"
]

for name in scenarios:

    ref = np.atleast_1d(
        np.genfromtxt(
            ROOT / f"{name}_reference.csv",
            delimiter=",",
            names=True
        )
    )

    data = np.atleast_1d(
        np.genfromtxt(
            ROOT / f"{name}_tracking.csv",
            delimiter=",",
            names=True
        )
    )

    if not data.size:
        continue

    fig, axes = plt.subplots(
        2, 2,
        figsize=(13, 9),
        constrained_layout=True
    )

    # 1. 参考路径与实际轨迹
    ax = axes[0, 0]

    ax.plot(
        ref["x"], ref["y"],
        "--", linewidth=2,
        label="Reference"
    )

    ax.plot(
        data["x"], data["y"],
        linewidth=1.5,
        label="Actual"
    )

    ax.scatter(
        data["x"][0],
        data["y"][0],
        label="Start"
    )

    ax.scatter(
        data["x"][-1],
        data["y"][-1],
        marker="x",
        label="End"
    )

    if name.startswith("detour"):

        ax.add_patch(
            Rectangle(
                (5, 3), 3, 3,
                color="gray",
                alpha=0.8
            )
        )

    if name == "reverse_parking":

        ax.add_patch(
            Rectangle(
                (0, 0), 8, 1.5,
                color="gray"
            )
        )

        ax.add_patch(
            Rectangle(
                (0, 2.5), 8, 1.5,
                color="gray"
            )
        )

    if name == "blocked":

        ax.add_patch(
            Rectangle(
                (4.4, 3.0), 0.1, 0.1,
                color="red"
            )
        )

    ax.set_title("Reference vs Actual")
    ax.set_aspect("equal")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.legend()
    ax.grid(alpha=0.2)

    # 2. 路径跟踪误差
    ax = axes[0, 1]

    ax.plot(
        data["time"],
        data["error"] * 100
    )

    ax.set_title("Tracking Error")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Error (cm)")
    ax.grid(alpha=0.3)

    # 3. 车辆速度曲线
    ax = axes[1, 0]

    ax.plot(
        data["time"],
        data["velocity"]
    )

    ax.axhline(0, linestyle="--")

    ax.set_title("Vehicle Velocity")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Velocity (m/s)")
    ax.grid(alpha=0.3)

    # 4. 转向角变化
    ax = axes[1, 1]

    ax.plot(
        data["time"],
        np.degrees(data["steer"])
    )

    ax.axhline(30, linestyle="--")
    ax.axhline(-30, linestyle="--")

    ax.set_title("Steering Angle")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Steering (deg)")
    ax.grid(alpha=0.3)

    fig.suptitle(name)

    output = ROOT / f"{name}.png"

    fig.savefig(output, dpi=180)

    plt.close(fig)

    print("Saved:", output)
