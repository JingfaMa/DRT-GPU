# 解析整轮性能日志，校验样本并导出逐轮数据和各阶段耗时中位数。
"""Check and export per-round raw samples and medians. All durations are ms."""
import argparse
import csv
import math
import re
from pathlib import Path
from statistics import median


def records(text, prefix):
    for line in text.splitlines():
        if line.startswith(prefix + " "):
            yield dict(pair.split("=", 1) for pair in line.split()[1:])


def save(path, records):
    with Path(path).open("w", newline="") as f:
        fields = list(dict.fromkeys(k for row in records for k in row))
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--prefix", type=Path)
    args = parser.parse_args()
    text = args.log.read_text()
    header = re.search(r"^Raw src3 orders, .*radius=([0-9.]+).*samples=(\d+) times=ms$", text, re.M)
    # The full suite also emits CHECK lines for single-cluster tests.
    if not header or "PASS original Engine::cluster" not in text[header.end():]:
        raise ValueError("Missing header or final check")
    text = text[header.end():].split("PASS original Engine::cluster", 1)[0]
    count = int(header[2])
    sizes = [8, 32, 65, 129, 257] if count > 1 or "CHECK n=257 " in text else [8, 65]
    checks = list(records(text, "CHECK"))
    rows = list(records(text, "RAW"))
    if [int(c["n"]) for c in checks] != sizes or len(rows) != 2 * len(sizes) * count:
        raise ValueError("Unexpected number of benchmark sizes or samples")
    result = []
    for check in checks:
        n = check["n"]
        launches = list(map(int, check["calls"].split("/")))
        if launches[0] < int(check["clusters"]) or int(check["members"]) < int(n):
            raise ValueError("Unexpected RR batches or coverage")
        row = dict(check, radius=header[1], launches=sum(launches), samples=count)
        for mode in ("normal", "split"):
            group = [r for r in rows if r["n"] == n and r["mode"] == mode]
            if [int(g["sample"]) for g in group] != list(range(1, count+1)):
                raise ValueError(f"Missing sample at {mode} {n}")
            for k in group[0]:
                if k in ("mode", "n", "sample"):
                    continue
                data = [float(g[k]) for g in group]
                if any(t < 0 or not math.isfinite(t) for t in data):
                    raise ValueError(f"Invalid duration at {mode} {n} {k}")
                field = "split_" + k if mode == "split" and k in ("total", "prep", "cluster", "route_stage") else k
                row[field] = f"{median(data):.7f}"
            if mode == "split":
                keys = ("gpu_rr", "gpu_fast", "gpu_full", "gpu_rv_other", "gpu_search")
                row["gpu_sum"] = f"{median(sum(float(g[k]) for k in keys) for g in group):.7f}"
        result.append(row)
    fields = "n clusters members launches cluster prep rr upload fast full rv_other search total gpu_sum".split()
    print(" ".join(fields))
    for row in result:
        print(" ".join(str(row[k]) for k in fields))
    if args.prefix:
        save(str(args.prefix)+"_samples.csv", rows)
        save(str(args.prefix)+"_medians.csv", result)


if __name__ == "__main__":
    main()
