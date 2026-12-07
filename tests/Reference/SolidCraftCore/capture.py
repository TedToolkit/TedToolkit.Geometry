"""Capture reference observations from SolidCraft's pinned SolidCore tree."""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SOLIDCRAFT = ROOT / "externals" / "solidcraft"
SOLIDCRAFT_COMMIT = "13a6beea21ffc0b256c746c4d794a2e9fa572c89"
SOURCE_COMMIT = "d8b62e4fedef39826d12e5956c7ebcd4402c23e6"
SOURCE_TREE = "61967f24afbc4a30f2de219c84eb7c8329f210c1"
TOOLCHAIN = "1.99.1"
DERIVATIVE_COUNT = 18


def encode_number(value: str) -> float | str:
    number = float(value)
    if math.isfinite(number):
        return number
    if math.isnan(number):
        return "NaN"
    return "Infinity" if number > 0 else "-Infinity"


def parse_spatial_constraints(output: str) -> dict:
    residuals = {}
    constructions = {}
    for line in output.splitlines():
        kind, key, *values = line.split("\t")
        if kind == "construction":
            if key in constructions:
                raise ValueError(f"Duplicate construction {key}")
            constructions[key] = [encode_number(value) for value in values]
        else:
            rows = residuals.setdefault(kind, [])
            if int(key) != len(rows) or len(values) != 1 + DERIVATIVE_COUNT:
                raise ValueError(f"Invalid residual row {kind}/{key}")
            rows.append([encode_number(value) for value in values])
    return {"residuals": residuals, "constructions": constructions}


def parse_numeric_observations(output: str) -> dict:
    observations = {}
    for line in output.splitlines():
        key, *values = line.split("\t")
        if not key or key in observations:
            raise ValueError(f"Invalid observation key {key!r}")
        observations[key] = [float(value) for value in values]
    return {"observations": observations}


def parse_record_observations(output: str) -> dict:
    observations = []
    records = {}
    for line in output.splitlines():
        if not line.startswith("record\t"):
            observations.append(line)
            continue
        _, key, value = line.split("\t", maxsplit=2)
        if key in records:
            raise ValueError(f"Duplicate record {key}")
        records[key] = json.loads(value)
    return {"records": records, **parse_numeric_observations("\n".join(observations))}


PARSERS = {
    "spatial-constraints": parse_spatial_constraints,
    "hermite-fit": parse_numeric_observations,
    "body-queries": parse_numeric_observations,
    "inward-offsets": parse_numeric_observations,
    "planar-offset-cancellation": parse_numeric_observations,
    "planar-branch-insets": parse_numeric_observations,
    "shell-shoulder-cuts": parse_numeric_observations,
    "volume-flux": parse_numeric_observations,
    "area-enclosure": parse_numeric_observations,
    "volume-moments": parse_numeric_observations,
    "mass-enclosure": parse_numeric_observations,
    "high-degree-measures": parse_numeric_observations,
    "path-plane": parse_numeric_observations,
    "face-normal-angles": parse_numeric_observations,
    "edge-contacts": parse_numeric_observations,
    "face-hits": parse_numeric_observations,
    "surface-and-joint-queries": parse_numeric_observations,
    "interior-overlap": parse_numeric_observations,
    "section-and-cope": parse_numeric_observations,
    "extended-levels-and-spacing": parse_numeric_observations,
    "bore-and-planar-boundaries": parse_numeric_observations,
    "hole-stacks": parse_numeric_observations,
    "entry-rise": parse_numeric_observations,
    "blend-transitions": parse_numeric_observations,
    "face-pairs-and-contact-bands": parse_numeric_observations,
    "parameter-lines": parse_numeric_observations,
    "rational-rims": parse_numeric_observations,
    "exact-curves": parse_numeric_observations,
    "datum-construction": parse_numeric_observations,
    "surface-datums": parse_numeric_observations,
    "curve-datums": parse_numeric_observations,
    "round-face-datums": parse_record_observations,
    "offset-face-definitions": parse_record_observations,
    "spline-spaces": parse_numeric_observations,
    "ordered-normal": parse_numeric_observations,
    "form-fill": parse_numeric_observations,
    "surface-linkage": parse_numeric_observations,
    "form-fill-chart": parse_numeric_observations,
    "quad-cap": parse_numeric_observations,
    "planar-spline-chart": parse_numeric_observations,
    "surface-evaluation-plan": parse_numeric_observations,
    "mesh-constraint-paths": parse_numeric_observations,
    "guided-brep-mesh": parse_numeric_observations,
    "geometric-fitting": parse_numeric_observations,
    "sampled-interpolation": parse_numeric_observations,
    "scan-datums": parse_numeric_observations,
    "swept-cutting-sheet": parse_numeric_observations,
    "section-reach": parse_numeric_observations,
    "form-control-cages": parse_numeric_observations,
    "catmull-clark": parse_numeric_observations,
    "form-curve-geometry": parse_numeric_observations,
    "form-boundary-match": parse_numeric_observations,
    "form-pipe-paths": parse_numeric_observations,
    "form-pipe-cages": parse_numeric_observations,
    "form-surface-replacement": parse_numeric_observations,
    "planar-segment-clearance": parse_numeric_observations,
    "form-editing": parse_numeric_observations,
    "mesh-edit-and-polyline-runs": parse_numeric_observations,
    "member-paths": parse_numeric_observations,
    "member-trim": parse_numeric_observations,
    "frame-gussets": parse_numeric_observations,
    "ruled-strip": parse_numeric_observations,
    "mid-sheet": parse_numeric_observations,
    "mid-joints": parse_numeric_observations,
    "centerline-lofts": parse_numeric_observations,
    "round-face-ends": parse_numeric_observations,
    "round-face-seats": parse_numeric_observations,
    "tooth-spline-curves": parse_numeric_observations,
    "tooth-curve-bounds": parse_numeric_observations,
    "involute-flanks": parse_numeric_observations,
    "tooth-outlines": parse_numeric_observations,
    "involute-shafts": parse_numeric_observations,
    "tooth-clearances": parse_numeric_observations,
    "master-splines": parse_numeric_observations,
    "straight-tooth-profiles": parse_numeric_observations,
    "tooth-sections": parse_numeric_observations,
    "tooth-fitting": parse_numeric_observations,
    "shaft-spline-plans": parse_numeric_observations,
    "portable-shaft-splines": parse_record_observations,
    "custom-threads": parse_record_observations,
    "thread-grooves": parse_record_observations,
    "custom-thread-drills": parse_record_observations,
    "thread-size-limits": parse_record_observations,
    "metric-thread-geometry": parse_record_observations,
    "iso-metric-tolerances": parse_record_observations,
    "unified-thread-catalogue": parse_record_observations,
    "unified-thread-limits": parse_record_observations,
    "unified-thread-grooves": parse_record_observations,
    "unified-tap-drills": parse_record_observations,
    "unj-threads": parse_record_observations,
    "unj-thread-grooves": parse_record_observations,
    "sti-threads": parse_record_observations,
    "sti-thread-grooves": parse_record_observations,
    "acme-threads": parse_record_observations,
    "acme-thread-grooves": parse_record_observations,
    "trapezoidal-plan-and-square": parse_record_observations,
    "trapezoidal-thread-limits": parse_record_observations,
    "buttress-threads": parse_record_observations,
    "knuckle-and-pg-threads": parse_record_observations,
    "whitworth-threads": parse_record_observations,
    "iso-pipe-threads": parse_record_observations,
    "american-taper-pipe-threads": parse_record_observations,
    "american-straight-pipe-threads": parse_record_observations,
    "hose-coupling-threads": parse_record_observations,
    "pipe-thread-tap-drills": parse_record_observations,
    "thread-catalogue-metadata": parse_record_observations,
    "thread-catalogue-listings": parse_record_observations,
    "thread-catalogue-numeric-lookup": parse_record_observations,
    "thread-catalogue-designations": parse_record_observations,
    "thread-catalogue-dimensions": parse_record_observations,
    "thread-catalogue-fit": parse_record_observations,
    "thread-catalogue-classes": parse_record_observations,
    "thread-catalogue-gauges": parse_record_observations,
    "thread-catalogue-write": parse_record_observations,
    "thread-catalogue-record": parse_record_observations,
    "thread-catalogue-drills": parse_record_observations,
    "thread-catalogue-grooves": parse_record_observations,
    "vertex-chamfer-plan": parse_record_observations,
    "faceted-volume": parse_record_observations,
    "facet-components": parse_record_observations,
    "facet-boundary": parse_record_observations,
    "facet-face-recovery": parse_record_observations,
    "facet-source-mesh": parse_record_observations,
    "facet-tubes": parse_record_observations,
    "facet-polygon-triangulation": parse_record_observations,
    "facet-profile-extrusion": parse_record_observations,
    "facet-sweep-plans": parse_record_observations,
    "facet-prism-recovery": parse_record_observations,
    "facet-half-space": parse_record_observations,
    "facet-circular-sampling": parse_record_observations,
    "facet-mapped-sections": parse_record_observations,
    "facet-paths-and-orientation": parse_record_observations,
    "facet-difference": parse_record_observations,
    "facet-shells": parse_record_observations,
    "facet-solid-groups": parse_record_observations,
    "facet-edge-repair": parse_record_observations,
    "facet-join": parse_record_observations,
    "facet-reconstruction-input": parse_record_observations,
    "facet-reconstruction": parse_record_observations,
    "facet-analytic-extrusion": parse_record_observations,
    "facet-shouldered-extrusion": parse_record_observations,
    "facet-hinted-extrusion": parse_record_observations,
    "facet-crossed-reconstruction": parse_record_observations,
    "facet-reduction-input": parse_record_observations,
    "facet-mesh-reduction": parse_record_observations,
    "sheet-flat-contacts": parse_record_observations,
    "sheet-contour-offset": parse_record_observations,
    "sheet-corner-tail": parse_record_observations,
    "sheet-feature-sections": parse_record_observations,
    "sheet-perforation-cuts": parse_record_observations,
    "sheet-folded-perforation": parse_record_observations,
    "sheet-bead-relations": parse_record_observations,
    "sheet-developed-beads": parse_record_observations,
    "sheet-bead-forms": parse_record_observations,
    "sheet-panel-geometry": parse_record_observations,
    "weld-bead-sections": parse_record_observations,
    "weld-bead-straight-solids": parse_record_observations,
    "weld-bead-planar-attachments": parse_record_observations,
    "weld-bead-face-definitions": parse_record_observations,
    "weld-bead-end-ramps": parse_record_observations,
    "iso-metric-thread-limits": parse_record_observations,
    "metric-thread-catalogue": parse_record_observations,
    "metric-thread-grooves": parse_record_observations,
    "metric-tap-drills": parse_record_observations,
    "profile-line-families": parse_numeric_observations,
}


def capture(fixture: str, target: Path) -> dict:
    identity = subprocess.check_output(
        ["git", "-C", SOLIDCRAFT, "rev-parse", "HEAD", "HEAD:solidcore"], text=True
    ).splitlines()
    dirty = subprocess.check_output(
        ["git", "-C", SOLIDCRAFT, "status", "--porcelain", "--", "solidcore"], text=True
    )
    if identity != [SOLIDCRAFT_COMMIT, SOURCE_TREE] or dirty:
        raise SystemExit("Capture requires the clean SolidCore tree of the fixed SolidCraft commit.")

    environment = dict(os.environ, RUSTUP_TOOLCHAIN=TOOLCHAIN)
    rustc = environment.get("RUSTC", "rustc")
    cargo = environment.get("CARGO", "cargo")
    version = subprocess.check_output([rustc, "--version"], env=environment, text=True)
    if not version.startswith(f"rustc {TOOLCHAIN} "):
        raise SystemExit(f"Expected Rust {TOOLCHAIN}, got {version.strip()}.")
    output = subprocess.check_output(
        [cargo, "run", "--locked", "--quiet", "--manifest-path", HERE / "Cargo.toml",
         "--target-dir", target, "--bin", fixture],
        cwd=ROOT, env=environment, encoding="utf-8",
    )
    return {
        "solidCraftCommit": SOLIDCRAFT_COMMIT,
        "sourceCommit": SOURCE_COMMIT,
        "sourceTree": SOURCE_TREE,
        "rustToolchain": TOOLCHAIN,
        **PARSERS[fixture](output),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", choices=PARSERS)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--target-dir", type=Path, default=ROOT / ".reference" / "solidcraft-core-probes")
    arguments = parser.parse_args()
    observations = capture(arguments.fixture, arguments.target_dir.resolve())
    arguments.output.write_text(json.dumps(observations, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
