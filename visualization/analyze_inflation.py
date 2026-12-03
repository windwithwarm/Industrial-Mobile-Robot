
import csv
from pathlib import Path

import matplotlib.pyplot as plt


ROOT = Path(__file__).resolve().parent
RESULTS = ROOT / "results"

csv_path = RESULTS / "inflation_benchmark.csv"

data = {}

with open(csv_path, newline="") as f:
    for row in csv.DictReader(f):
        algorithm = row["algorithm"]
        radius = int(row["inflation_radius_cells"])

        data.setdefault(algorithm, []).append({
            "radius": radius,
            "success": float(row["success_rate_percent"]),
            "time": float(row["mean_time_ms"]),
            "p95": float(row["p95_time_ms"]),
            "expanded": float(row["mean_expanded_nodes"]),
            "path": float(row["mean_path_length_cells"]),
        })

for values in data.values():
    values.sort(key=lambda x: x["radius"])


def plot_metric(key, title, ylabel, filename):
    fig, ax = plt.subplots(figsize=(9, 5))

    for algorithm, values in data.items():
        x = [item["radius"] for item in values]
        y = [item[key] for item in values]

        ax.plot(
            x,
            y,
            marker="o",
            linewidth=2,
            label=algorithm
        )

    ax.set_title(title)
    ax.set_xlabel("Inflation Radius (cells)")
    ax.set_ylabel(ylabel)
    ax.grid(True, alpha=0.3)
    ax.legend()

    fig.tight_layout()
    output = RESULTS / filename
    fig.savefig(output, dpi=200)
    plt.close(fig)

    print(f"Saved: {output}")


plot_metric(
    "success",
    "Planning Success Rate vs Inflation Radius",
    "Success Rate (%)",
    "inflation_success_rate.png"
)

plot_metric(
    "time",
    "Planning Time vs Inflation Radius",
    "Mean Planning Time (ms)",
    "inflation_planning_time.png"
)

plot_metric(
    "expanded",
    "Expanded Nodes vs Inflation Radius",
    "Mean Expanded Nodes",
    "inflation_expanded_nodes.png"
)

plot_metric(
    "p95",
    "P95 Planning Time vs Inflation Radius",
    "P95 Planning Time (ms)",
    "inflation_p95_time.png"
)

print("\nAnalysis completed.")
