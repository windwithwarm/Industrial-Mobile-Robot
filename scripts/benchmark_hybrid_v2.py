
from pathlib import Path
from statistics import median
import subprocess
import csv

ROOT = Path(__file__).resolve().parent.parent

OUTPUT = ROOT / "results" / "hybrid_performance"

OUTPUT.mkdir(parents=True, exist_ok=True)

REPEAT = 5

executables = {
    "V1": ROOT / "build-hybrid/test_hybrid_astar_v1",
    "V2": ROOT / "build-hybrid/test_hybrid_astar_v2",
}

records = []


# 1. 交替运行两个版本，减少运行顺序影响
for i in range(REPEAT):

    order = (
        ["V1", "V2"]
        if i % 2 == 0
        else ["V2", "V1"]
    )

    for version in order:

        run_dir = OUTPUT / version / f"run_{i + 1}"

        run_dir.mkdir(
            parents=True,
            exist_ok=True
        )

        print(
            f"Running {version}: {i + 1}/{REPEAT}",
            flush=True
        )

        log_file = run_dir / "run.log"

        with log_file.open("w") as log:

            subprocess.run(
                [str(executables[version])],
                cwd=run_dir,
                stdout=log,
                stderr=subprocess.STDOUT,
                check=True
            )

        csv_path = (
            run_dir
            / "results/hybrid_astar/benchmark.csv"
        )

        with csv_path.open() as file:

            reader = csv.DictReader(file)

            for row in reader:

                row["version"] = version

                row["run"] = i + 1

                records.append(row)


# 2. 保存全部原始实验数据
raw_path = OUTPUT / "benchmark_raw.csv"

with raw_path.open("w", newline="") as file:

    writer = csv.DictWriter(
        file,
        fieldnames=list(records[0].keys())
    )

    writer.writeheader()

    writer.writerows(records)


# 3. 汇总每个场景
scenarios = list(dict.fromkeys(
    row["scenario"] for row in records
))

summary = []

for scenario in scenarios:

    groups = {}

    for version in executables:

        rows = [
            row for row in records
            if row["scenario"] == scenario
            and row["version"] == version
        ]

        times = [
            float(row["time_ms"])
            for row in rows
        ]

        groups[version] = {

            "median_time": median(times),

            "min_time": min(times),

            "max_time": max(times),

            "expanded": median([
                int(row["expanded"])
                for row in rows
            ]),

            "length": median([
                float(row["length_m"])
                for row in rows
            ]),

            "risk": median([
                float(row["mean_reference_cost"])
                for row in rows
            ]),

            "status": "|".join(sorted({
                row["status"] for row in rows
            })),

            "success_rate": sum(
                row["status"] == "SUCCESS"
                for row in rows
            ) / len(rows),
        }

    v1 = groups["V1"]
    v2 = groups["V2"]

    speedup = (
        v1["median_time"] / v2["median_time"]
        if v2["median_time"] > 0
        else 0
    )

    reduction = (
        1 - v2["expanded"] / v1["expanded"]
        if v1["expanded"] > 0
        else 0
    )

    result = {

        "scenario": scenario,

        "v1_status": v1["status"],
        "v2_status": v2["status"],

        "v1_success_rate": v1["success_rate"],
        "v2_success_rate": v2["success_rate"],

        "v1_median_ms": v1["median_time"],
        "v2_median_ms": v2["median_time"],

        "v1_min_ms": v1["min_time"],
        "v2_min_ms": v2["min_time"],

        "v1_max_ms": v1["max_time"],
        "v2_max_ms": v2["max_time"],

        "speedup": round(speedup, 3),

        "v1_expanded": v1["expanded"],
        "v2_expanded": v2["expanded"],

        "node_reduction_percent":
            round(reduction * 100, 2),

        "v1_length": v1["length"],
        "v2_length": v2["length"],

        "v1_mean_risk": v1["risk"],
        "v2_mean_risk": v2["risk"],
    }

    summary.append(result)

    print(
        f"{scenario:22s} "
        f"{v1['median_time']:10.3f} ms -> "
        f"{v2['median_time']:10.3f} ms | "
        f"speedup={speedup:.2f}x"
    )


# 4. 保存统计结果
summary_path = OUTPUT / "benchmark_summary.csv"

with summary_path.open("w", newline="") as file:

    writer = csv.DictWriter(
        file,
        fieldnames=list(summary[0].keys())
    )

    writer.writeheader()

    writer.writerows(summary)

print("\nRaw data:", raw_path)
print("Summary:", summary_path)
