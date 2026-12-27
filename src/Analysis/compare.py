"""比较两份已生成的 metrics.csv，保留指标名和单位。"""

import argparse
import csv
from pathlib import Path


def read_metrics(folder):
    with (folder / "metrics.csv").open(newline="") as file:
        return {row["metric"]: (row["value"], row["unit"]) for row in csv.DictReader(file)}


def compare(before, after):
    for name, (old, unit) in before.items():
        if name not in after:
            continue
        new, new_unit = after[name]
        if new_unit != unit:
            raise ValueError(f"{name} 的单位不同，不能直接比较")
        delta = percent = ""
        if old and new:
            change = float(new) - float(old)
            delta = f"{change:.6g}"
            if float(old) != 0:
                percent = f"{100 * change / abs(float(old)):.4g}"
        yield [name, unit, old, new, delta, percent]


def main():
    parser = argparse.ArgumentParser(description="按同名同单位指标对照两次分析")
    parser.add_argument("before", type=Path, help="第一次分析结果目录")
    parser.add_argument("after", type=Path, help="第二次分析结果目录")
    parser.add_argument("--out", type=Path, help="输出目录")
    args = parser.parse_args()
    try:
        before = read_metrics(args.before)
        after = read_metrics(args.after)
        rows = list(compare(before, after))
        if not rows:
            raise ValueError("没有共同指标")
        output = args.out or args.after / f"vs_{args.before.name}"
        output.mkdir(parents=True, exist_ok=True)
        with (output / "comparison.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["metric", "unit", "before", "after", "delta", "delta_percent"])
            writer.writerows(rows)
        lines = [
            "# 实验对比", "", f"- 前 `{args.before.resolve()}`", f"- 后 `{args.after.resolve()}`", "",
            "先核对工况、时间窗和有效样本数。差值为后减前，变化率以原值绝对值为分母，原值为零时留空。",
            "", "| 指标 | 单位 | 前 | 后 | 差值 | 变化率 (%) |", "|---|---|---:|---:|---:|---:|",
        ]
        lines.extend("| " + " | ".join(row) + " |" for row in rows)
        missing = sorted(before.keys() ^ after.keys())
        if missing:
            lines.extend(["", "只有一侧记录的指标", "", "、".join(missing)])
        (output / "comparison.md").write_text("\n".join(lines) + "\n")
        print(f"对比 {len(rows)} 项，结果保存在 {output}")
    except (OSError, ValueError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
