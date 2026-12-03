
import csv
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt


ROOT = Path(__file__).resolve().parent
RESULTS = ROOT / "results"


def load_map(filename):
    data = np.zeros((120, 200), dtype=np.uint8)

    with open(RESULTS / filename, newline="") as f:
        for item in csv.DictReader(f):
            row = int(item["row"])
            col = int(item["col"])
            data[row, col] = int(item["obstacle"])

    return data


def load_path(filename):
    rows = []
    cols = []

    with open(RESULTS / filename, newline="") as f:
        for item in csv.DictReader(f):
            rows.append(int(item["row"]))
            cols.append(int(item["col"]))

    return np.array(rows), np.array(cols)


def main():
    raw_map = load_map("warehouse_raw_map.csv")
    planning_map = load_map("warehouse_planning_map.csv")

    dijkstra_row, dijkstra_col = load_path("dijkstra_path.csv")
    astar_row, astar_col = load_path("astar_path.csv")

    fig, axes = plt.subplots(1, 3, figsize=(20, 7))

    # 原始仓库地图
    axes[0].imshow(raw_map, cmap="Greys", origin="upper")
    axes[0].set_title("Raw Warehouse Map")

    # 膨胀后的规划地图
    axes[1].imshow(planning_map, cmap="Greys", origin="upper")
    axes[1].set_title("Inflated Planning Map")

    # A* 和 Dijkstra 路径
    axes[2].imshow(planning_map, cmap="Greys", origin="upper")

    axes[2].plot(
        dijkstra_col,
        dijkstra_row,
        color="royalblue",
        linewidth=2,
        label="Dijkstra"
    )

    axes[2].plot(
        astar_col,
        astar_row,
        color="orange",
        linestyle="--",
        linewidth=1.5,
        label="A*"
    )

    axes[2].scatter(8, 60, marker="o", s=90, label="Start")
    axes[2].scatter(190, 60, marker="*", s=140, label="Goal")

    axes[2].set_title("Global Path Planning")
    axes[2].legend()

    for ax in axes:
        ax.set_xlabel("Column")
        ax.set_ylabel("Row")
        ax.set_aspect("equal")

    plt.tight_layout()

    output = RESULTS / "warehouse_path_comparison.png"
    plt.savefig(output, dpi=200, bbox_inches="tight")

    print(f"Visualization saved: {output}")


if __name__ == "__main__":
    main()
