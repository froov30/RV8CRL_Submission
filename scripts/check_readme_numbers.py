#!/usr/bin/env python3
"""Check that every decimal number in README's results block comes from the committed results.

  python3 scripts/check_readme_numbers.py

The results block is the text between `<!-- RESULTS -->` and `<!-- /RESULTS -->`. Every number written with
a decimal point (97.3, 0.048, 3.0) must occur verbatim in a committed results report, results/*/*.md
(summary.md, harness_validation.md, manipulability.md, collision_ablation.md, ...). Integers (query counts,
repeats, run counts) and numbers inside `inline code` (configuration values) are not checked. Exits 1 and lists
the numbers that were not found.
"""
import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
NUMBER = re.compile(r"(?<![\w.])\d+\.\d+(?![\w.]*\d)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--readme", type=Path, default=ROOT / "README.md")
    args = ap.parse_args()

    reports = sorted((ROOT / "results").glob("*/*.md"))
    readme = args.readme.read_text()
    match = re.search(r"<!-- RESULTS -->(.*?)<!-- /RESULTS -->", readme, re.S)
    if not match:
        sys.exit(f"{args.readme}: no <!-- RESULTS --> ... <!-- /RESULTS --> block")
    block = re.sub(r"\]\([^)]*\)", "]", match.group(1))  # link targets are paths, not numbers
    block = re.sub(r"`[^`]*`", "", block)  # configuration values, not results
    source = "\n".join(p.read_text() for p in reports)

    numbers = NUMBER.findall(block)
    missing = sorted({n for n in numbers if not re.search(rf"(?<![\d.]){re.escape(n)}(?!\d)", source)})
    print(f"{len(numbers)} numbers in the README results block, checked against {len(reports)} results reports")
    if missing:
        print("not found in the results: " + ", ".join(missing))
        sys.exit(1)


if __name__ == "__main__":
    main()
