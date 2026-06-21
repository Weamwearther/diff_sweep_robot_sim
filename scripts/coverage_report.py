#!/usr/bin/env python3
import argparse
import csv
import math
from pathlib import Path


def read_xy_csv(path):
    rows = []
    with open(path, newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            rows.append((float(row["x"]), float(row["y"])))
    return rows


def main():
    parser = argparse.ArgumentParser(description="Compute simple sweepbot trajectory metrics from x,y CSV.")
    parser.add_argument("csv", type=Path, help="CSV with x and y columns")
    parser.add_argument("--cell-size", type=float, default=0.18)
    args = parser.parse_args()

    points = read_xy_csv(args.csv)
    distance = 0.0
    visited = set()
    for a, b in zip(points, points[1:]):
        distance += math.hypot(b[0] - a[0], b[1] - a[1])
    for x, y in points:
        visited.add((round(x / args.cell_size), round(y / args.cell_size)))

    print(f"points: {len(points)}")
    print(f"path_length_m: {distance:.3f}")
    print(f"visited_cells: {len(visited)}")


if __name__ == "__main__":
    main()
