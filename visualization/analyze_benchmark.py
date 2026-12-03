
import os
import pandas as pd
import matplotlib.pyplot as plt

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(BASE_DIR, "benchmark_results")

raw_file = os.path.join(DATA_DIR, "benchmark_raw.csv")
df = pd.read_csv(raw_file)

# 1. 基础数据清洗
df["planning_time_ms"] = pd.to_numeric(
    df["planning_time_ms"]
)
df["expanded_nodes"] = pd.to_numeric(
    df["expanded_nodes"]
)
df["path_length"] = pd.to_numeric(
    df["path_length"]
)
df["path_valid"] = pd.to_numeric(
    df["path_valid"]
)

# 2. 按场景和算法统计
summary = (
    df.groupby(["scenario", "algorithm"])
    .agg(
        success_rate=("path_valid", "mean"),
        mean_time_ms=("planning_time_ms", "mean"),
        median_time_ms=("planning_time_ms", "median"),
        p95_time_ms=(
            "planning_time_ms",
            lambda x: x.quantile(0.95)
        ),
        mean_expanded_nodes=("expanded_nodes", "mean"),
        mean_path_length=(
            "path_length",
            lambda x: x[x >= 0].mean()
        )
    )
    .reset_index()
)

summary["success_rate"] *= 100

summary.to_csv(
    os.path.join(DATA_DIR, "benchmark_summary.csv"),
    index=False
)

print("\n===== Benchmark Summary =====")
print(summary.round(3).to_string(index=False))

# 3. 规划耗时对比
for metric, title, ylabel, filename in [
    (
        "median_time_ms",
        "Median Planning Time",
        "Time (ms)",
        "median_time.png"
    ),
    (
        "p95_time_ms",
        "P95 Planning Time",
        "Time (ms)",
        "p95_time.png"
    ),
    (
        "mean_expanded_nodes",
        "Mean Expanded Nodes",
        "Expanded Nodes",
        "expanded_nodes.png"
    ),
]:
    pivot = summary.pivot(
        index="scenario",
        columns="algorithm",
        values=metric
    )

    ax = pivot.plot(
        kind="bar",
        figsize=(15, 6),
        width=0.8
    )

    ax.set_title(title)
    ax.set_ylabel(ylabel)
    ax.set_xlabel("Scenario")
    ax.grid(axis="y", alpha=0.3)
    plt.xticks(rotation=40, ha="right")
    plt.tight_layout()

    plt.savefig(
        os.path.join(DATA_DIR, filename),
        dpi=200
    )
    plt.close()

# 4. 路径成功率
pivot_success = summary.pivot(
    index="scenario",
    columns="algorithm",
    values="success_rate"
)

ax = pivot_success.plot(
    kind="bar",
    figsize=(15, 6)
)

ax.set_title("Path Planning Success Rate")
ax.set_ylabel("Success Rate (%)")
ax.set_ylim(0, 105)
ax.grid(axis="y", alpha=0.3)

plt.xticks(rotation=40, ha="right")
plt.tight_layout()

plt.savefig(
    os.path.join(DATA_DIR, "success_rate.png"),
    dpi=200
)
plt.close()

# 5. 输出汇总结果
print("\nGenerated:")
for filename in [
    "benchmark_summary.csv",
    "median_time.png",
    "p95_time.png",
    "expanded_nodes.png",
    "success_rate.png"
]:
    print(filename)

print("\nAnalysis completed!")
