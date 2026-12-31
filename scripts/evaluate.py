"""Recalculate Table 3 from held-out predictions. No fitting or SUMO required."""

import argparse
import csv
import math
from itertools import product
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REFERENCE = ROOT / "results" / "tables" / "table3_comparison.csv"
ROADS = ("YTDJ", "RML", "XAM-N6", "highD58")
# Prediction column -> row label in the paper, in Table 3 order.
MODELS = {
    "Greenshields": "Greenshields",
    "Underwood": "Underwood",
    "三角形": "三角形",
    "Qin17": "秦严严等[4]",
    "QW19": "Qin和Wang[25]",
    "Jiang23": "Jiang等[26]",
    "Yu24": "Yu等[27]",
    "D": "本文模型",
}


def evaluate(path):
    # Each of the 15 test seeds covers 11 CAV shares per road. The first
    # minute is warm-up, leaving 162 ten-second intervals per simulation.
    seeds = [101 * i for i in range(4, 19)]
    shares = [i / 10 for i in range(11)]
    times = range(60, 1680, 10)
    remaining = set(product(ROADS, seeds, shares, times))
    squared_errors = {name: dict.fromkeys(ROADS, 0.0) for name in MODELS}
    observed = []

    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        header = rows.fieldnames or []
        required = {"scene", "seed", "p", "start_s", "k", "q", *MODELS}
        if required.difference(header) or len(header) != len(set(header)):
            raise ValueError("Check predictions.csv for missing or duplicate column names.")
        for line, row in enumerate(rows, 2):
            try:
                road = row["scene"]
                key = road, int(row["seed"]), float(row["p"]), int(row["start_s"])
                values = {field: float(row[field]) for field in ("k", "q", *MODELS)}
            except (ValueError, TypeError) as error:
                raise ValueError(f"Row {line}: missing or invalid number.") from error
            if None in row or not all(map(math.isfinite, values.values())):
                raise ValueError(f"Row {line}: extra fields or non-finite values.")
            if key not in remaining:
                raise ValueError(f"Row {line}: unexpected or duplicate test interval {key}.")
            remaining.remove(key)

            q = values["q"]
            observed.append(q)
            for model in MODELS:
                squared_errors[model][road] += (q - values[model]) ** 2

    if remaining:
        raise ValueError(f"Missing {len(remaining)} test intervals, starting with {min(remaining)}.")

    # Compute both overall metrics across all intervals. Averaging road
    # RMSEs or computing a separate mean flow per road changes the result.
    n = len(observed)
    per_road = n // len(ROADS)
    mean = math.fsum(observed) / n
    total_variation = math.fsum((q - mean) ** 2 for q in observed)
    if total_variation == 0:
        raise ValueError("All observed flows are equal. R^2 is undefined.")

    scores = {}
    for model, errors in squared_errors.items():
        total = sum(errors.values())
        local = [math.sqrt(errors[road] / per_road) for road in ROADS]
        scores[model] = [*local, math.sqrt(total / n), 1 - total / total_variation]
    print(f"{n:,} intervals across {len(seeds)} held-out seeds. RMSE in veh/h per lane.")
    return scores


def display_name(model):
    return "Triangular" if model == "三角形" else model


def check_table(scores):
    with REFERENCE.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        paper = {row["模型"]: row for row in rows}
    fields = ("YTDJ", "RML", "XAM-N6", "highD 58", "全部", "R²")
    print(f"{'Model':<14}{'YTDJ':>10}{'RML':>10}{'XAM-N6':>10}{'highD 58':>10}{'Overall':>10}{'R^2':>9}")
    differences = []
    for model, values in scores.items():
        label = display_name(model)
        print(f"{label:<14}" + "".join(f"{value:10.1f}" for value in values[:-1]) + f"{values[-1]:9.3f}")
        for field, value in zip(fields, values):
            expected = float(paper[MODELS[model]][field])
            digits = 3 if field == "R²" else 1
            if round(value, digits) != round(expected, digits):
                differences.append(f"{label}, {field}: {value:.{digits}f} vs {expected:.{digits}f}")

    best = min(scores, key=lambda name: scores[name][-2])
    print(f"Lowest overall RMSE: {display_name(best)} ({scores[best][-2]:.1f} veh/h per lane)")
    if differences:
        raise ValueError(f"{len(differences)} differences from Table 3. First: {differences[0]}")
    print("PASS: all 48 values match Table 3 at the published precision.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("predictions", nargs="?", type=Path,
                        default=ROOT / "results" / "model" / "predictions.csv")
    args = parser.parse_args()
    try:
        check_table(evaluate(args.predictions))
    except (OSError, ValueError, OverflowError, KeyError, csv.Error) as error:
        parser.exit(1, f"Evaluation failed: {error}\n")
