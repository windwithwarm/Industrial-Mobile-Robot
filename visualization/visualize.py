
import os
import pandas as pd
import matplotlib.pyplot as plt

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(BASE_DIR, "results")

map_df = pd.read_csv(os.path.join(DATA_DIR, "map.csv"))
search_df = pd.read_csv(
    os.path.join(DATA_DIR, "search_results.csv")
)
metrics_df = pd.read_csv(
    os.path.join(DATA_DIR, "metrics.csv")
)

# 获取地图尺寸
rows = int(map_df["row"].max()) + 1
cols = int(map_df["col"].max()) + 1

grid = map_df.pivot(
    index="row",
    columns="col",
    values="is_obstacle"
).values

algorithms = ["Dijkstra", "AStar"]

# ==========================
# 1. 搜索过程可视化
# ==========================

fig, axes = plt.subplots(1, 2, figsize=(16, 8))

for ax, algorithm in zip(axes, algorithms):
    data = search_df[
        search_df["algorithm"] == algorithm
    ]

    expanded = data[data["type"] == "expanded"]
    path = data[data["type"] == "path"]

    ax.imshow(
        grid,
        cmap="Greys",
        origin="upper",
        interpolation="nearest"
    )

    # 搜索扩展节点
    if not expanded.empty:
        ax.scatter(
            expanded["col"],
            expanded["row"],
            c=expanded["order"],
            cmap="Blues",
            s=20,
            alpha=0.65,
            label="Expanded nodes"
        )

    # 最终路径
    if not path.empty:
        ax.plot(
            path["col"],
            path["row"],
            color="red",
            linewidth=2.5,
            marker="o",
            markersize=3,
            label="Final path"
        )

        start = path.iloc[0]
        goal = path.iloc[-1]

        ax.scatter(
            start["col"],
            start["row"],
            color="green",
            marker="s",
            s=100,
            label="Start",
            zorder=5
        )

        ax.scatter(
            goal["col"],
            goal["row"],
            color="orange",
            marker="*",
            s=180,
            label="Goal",
            zorder=5
        )

    ax.set_title(algorithm)
    ax.set_xlabel("Column")
    ax.set_ylabel("Row")
    ax.set_xticks(range(0, cols, 2))
    ax.set_yticks(range(0, rows, 2))
    ax.grid(alpha=0.2)
    ax.legend(loc="upper right")

plt.suptitle(
    "Dijkstra vs A* Path Planning",
    fontsize=16
)
plt.tight_layout()

plt.savefig(
    os.path.join(DATA_DIR, "path_comparison.png"),
    dpi=200
)

# ==========================
# 2. 扩展节点数量对比
# ==========================

fig, ax = plt.subplots(figsize=(8, 5))

ax.bar(
    metrics_df["algorithm"],
    metrics_df["expanded_nodes"]
)

ax.set_title("Expanded Nodes Comparison")
ax.set_ylabel("Number of Expanded Nodes")
ax.grid(axis="y", alpha=0.3)

for i, value in enumerate(metrics_df["expanded_nodes"]):
    ax.text(i, value, str(value), ha="center", va="bottom")

plt.tight_layout()

plt.savefig(
    os.path.join(DATA_DIR, "expanded_nodes.png"),
    dpi=200
)

# ==========================
# 3. 路径长度和规划耗时
# ==========================

fig, axes = plt.subplots(1, 2, figsize=(12, 5))

axes[0].bar(
    metrics_df["algorithm"],
    metrics_df["path_length"]
)
axes[0].set_title("Path Length")
axes[0].set_ylabel("Number of Steps")

axes[1].bar(
    metrics_df["algorithm"],
    metrics_df["planning_time_ms"]
)
axes[1].set_title("Planning Time")
axes[1].set_ylabel("Milliseconds")

for ax in axes:
    ax.grid(axis="y", alpha=0.3)

plt.tight_layout()

plt.savefig(
    os.path.join(DATA_DIR, "performance_comparison.png"),
    dpi=200
)

print("Visualization completed!")
print(f"Results saved in: {DATA_DIR}")

print("\nPerformance metrics:")
print(metrics_df.to_string(index=False))

plt.show()
