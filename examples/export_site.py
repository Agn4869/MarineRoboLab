"""Build the static learning site dataset from a complete atlas run."""
import csv
import json
from pathlib import Path
from statistics import mean


def export(root):
    source = root / "runs/atlas"
    docs = root / "docs/atlas"
    result = {}
    for report in sorted(docs.glob("*.md")):
        name = report.stem
        if name == "README":
            continue
        text = report.read_text(encoding="utf-8")
        result[name] = dict(title=text.split(" · ")[0][2:], intro=text.split("## 用了什么方法\n\n")[1].split("\n")[0])
    for name in [*result, "PID"]:
        metrics = json.loads((source / f"{name}.json").read_text())
        plan = "500" in metrics
        fields = ("x", "y") if plan else ("north_m", "east_m", "error_m", "rudder_rad")
        seeds = list(metrics)[:4] if plan else list(metrics)
        series = {seed: [] for seed in seeds}
        with (source / f"{name}.csv").open() as stream:
            for row in csv.DictReader(stream):
                seed = row["seed"]
                if seed not in seeds:
                    continue
                if plan:
                    metrics[seed]["circle"] = [float(row[k]) for k in ("cx", "cy", "radius")]
                elif round(float(row["time_s"])*10) % 5:
                    continue
                series[seed].append([round(float(row[k]), 5) for k in fields])
        for points in series.values():
            if len(points) != (41 if plan else 180):
                raise ValueError(f"Incomplete trajectory for {name}")
            if not plan:
                points.insert(0, [0]*4)
        keys = ("length", "success") if plan else ("rmse", "command_variation")
        result.setdefault(name, {}).update(series=series, metrics=metrics,
                                            avg=[mean(m[k] for m in metrics.values()) for k in keys])
    target = root / "site/data.js"
    target.write_text("const atlas = " + json.dumps(result, ensure_ascii=False, allow_nan=False,
                                                    separators=(",", ":")) + ";\n", encoding="utf-8")


if __name__ == "__main__":
    export(Path(__file__).resolve().parents[1])
