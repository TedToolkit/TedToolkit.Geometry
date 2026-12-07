"""Count pinned geometry source units with verified managed evidence."""

import argparse
from pathlib import PurePosixPath
import re
import subprocess


from solidcore_source import ROOT, SOLIDCRAFT, pinned_source

LEDGER = ROOT / "docs" / "porting" / "solidcore.md"
GEOMETRY_CRATES = (
    "solidcore", "solidcore-record", "solidcore-convert", "solidcore-ops", "solidcore-tess",
    "solidcore-step", "solidcore-cadir", "step-export", "solidcore-ssi", "ssi", "nurbs-grid-mesh",
)
SOURCE = re.compile(r"(?<![\w./-])(?:[\w.-]+/)*(?:[\w.-]+|\{[\w., -]+\})\.rs")
PINNED_EVIDENCE = re.compile(r"\b(?:Rust|SolidCore)\b|\.solidcore\.json\b", re.IGNORECASE)


def is_production_rust(path):
    source = PurePosixPath(path)
    directories = source.parts[3:-1]
    if {"bin", "examples", "benches", "fixtures", "tests", "test_support"}.intersection(directories):
        return False
    stem = source.stem
    return source.suffix == ".rs" and stem not in {"tests", "fixtures", "test_support"} and not stem.endswith(
        ("_test", "_tests", "_fixture", "_fixtures")
    )


def inventory():
    tree = pinned_source(require_clean=False)["sourceTree"]
    paths = [f"crates/{crate}/src" for crate in GEOMETRY_CRATES]
    entries = subprocess.check_output(
        ["git", "-C", SOLIDCRAFT, "ls-tree", "-r", "--name-only", tree, "--", *paths], text=True
    ).splitlines()
    units = sorted(path for path in entries if is_production_rust(path))
    if not units or any(not any(unit.startswith(f"{path}/") for unit in units) for path in paths):
        raise ValueError("The pinned geometry source inventory is incomplete")
    return units


def expand_paths(reference):
    prefix, marker, group = reference.partition("{")
    if not marker:
        yield reference
    else:
        options, _, suffix = group.partition("}")
        for option in options.split(","):
            yield f"{prefix}{option.strip()}{suffix}"


def evidenced_units(units):
    suffix_index = {}
    for unit in units:
        parts = unit.split("/")
        for start in range(len(parts)):
            suffix_index.setdefault("/".join(parts[start:]), []).append(unit)

    evidence = {}
    for line, text in enumerate(LEDGER.read_text(encoding="utf-8").splitlines(), 1):
        if not text.startswith("| ") or not text.endswith(" |"):
            continue
        cells = text[2:-2].split(" | ")
        if len(cells) != 4:
            continue
        _, source, managed, status = cells
        if not status.startswith(("Verified ", "All source rows covered.")) or not PINNED_EVIDENCE.search(managed):
            continue
        for citation in SOURCE.findall(source):
            for reference in expand_paths(citation):
                matches = suffix_index.get(reference, ())
                if len(matches) == 1:
                    evidence.setdefault(matches[0], []).append(line)
    return evidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--show-evidence", action="store_true", help="List credited source paths and ledger lines.")
    args = parser.parse_args()
    units = inventory()
    evidence = evidenced_units(units)
    print(f"SolidCore ledger evidence: {len(evidence)}/{len(units)} source units (includes historical comparisons)")
    if args.show_evidence:
        for path in sorted(evidence):
            print(f"{path}\t{','.join(map(str, dict.fromkeys(evidence[path])))}")


if __name__ == "__main__":
    main()
