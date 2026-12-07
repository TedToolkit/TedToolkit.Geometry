"""List the kernel units declared by the pinned SolidCore source tree."""

import argparse
import csv
import io
import tomllib


from solidcore_source import CHECKOUT, ROOT, pinned_source

OUTPUT = ROOT / "docs" / "porting" / "solidcore-units.tsv"


def inventory():
    pinned_source(require_clean=True)
    buffer = io.StringIO()
    rows = csv.writer(buffer, delimiter="\t", lineterminator="\n")
    rows.writerow(("unit", "rust_module", "upstream_status", "plan_path"))
    paths = sorted((CHECKOUT / "plan" / "units").glob("*.toml"))
    if not paths:
        raise ValueError("The pinned SolidCore source has no unit plan")
    for path in paths:
        unit = tomllib.loads(path.read_text(encoding="utf-8"))
        if unit["id"] != path.stem:
            raise ValueError(f"Incorrect unit ID in {path.name}")
        rows.writerow((unit["id"], unit["rust_module"], unit["status"], path.relative_to(CHECKOUT).as_posix()))
    return buffer.getvalue(), len(paths)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    text, count = inventory()
    if args.check:
        if OUTPUT.read_text(encoding="utf-8") != text:
            raise ValueError("The SolidCore unit inventory is out of date")
    else:
        OUTPUT.write_text(text, encoding="utf-8", newline="\n")
    print(f"{OUTPUT.name}: {count} units")


if __name__ == "__main__":
    main()
