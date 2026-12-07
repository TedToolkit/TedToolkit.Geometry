"""Run the pinned SolidCraft Sketch solver and write constraint observations."""

import argparse
import json
import os
from pathlib import Path
import subprocess


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
UPSTREAM = ROOT / "externals" / "solidcraft"


def capture(target: Path, probe: str) -> dict:
    pin = subprocess.check_output(
        ["git", "rev-parse", ":externals/solidcraft"], cwd=ROOT, text=True
    ).strip()
    checkout = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=UPSTREAM, text=True).strip()
    if checkout != pin or subprocess.run(["git", "diff", "HEAD", "--quiet"], cwd=UPSTREAM).returncode:
        raise SystemExit("Capture requires the clean, pinned SolidCraft checkout.")

    cargo = os.environ.get("CARGO", "cargo")
    rustc = os.environ.get("RUSTC", "rustc")
    build = [cargo, "build", "--locked", "-p", "solidcraft-sketch", "--lib", "--target-dir", target]
    externs = []
    dependency = {
        "wire_constraints": "solidcraft_kernel",
        "freeform_offsets": "solidcraft_geom",
        "freeform_chain_offsets": "solidcraft_geom",
    }.get(probe)
    if dependency is not None:
        output = subprocess.check_output([*build, "--message-format=json"], cwd=UPSTREAM, text=True, encoding="utf-8")
        artifacts = {
            filename
            for line in output.splitlines()
            if (message := json.loads(line)).get("reason") == "compiler-artifact"
            and message["target"]["name"] == dependency
            for filename in message["filenames"]
            if filename.endswith(".rlib")
        }
        if len(artifacts) != 1:
            raise SystemExit(f"The probe requires the exact {dependency} artifact used by the Sketch build.")
        externs = ["--extern", f"{dependency}={artifacts.pop()}"]
    else:
        subprocess.run(build, cwd=UPSTREAM, check=True)
    debug = target / "debug"
    executable = target / (f"{probe}.exe" if os.name == "nt" else probe)
    subprocess.run(
        [
            rustc, "--edition=2024", HERE / f"{probe}.rs",
            "--extern", f"solidcraft_sketch={debug / 'libsolidcraft_sketch.rlib'}",
            *externs,
            "-L", f"dependency={debug / 'deps'}", "-o", executable,
        ],
        cwd=UPSTREAM,
        check=True,
    )
    cases = json.loads(subprocess.check_output([executable], cwd=ROOT))
    return {"commit": pin, "cases": cases}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target-dir", type=Path, default=ROOT / ".reference" / "sketch-rust-target")
    parser.add_argument(
        "--probe",
        choices=("point_constraints", "circle_constraints", "arc_constraints", "segment_constraints",
                 "point_curve_constraints", "round_point_constraints", "curve_pair_constraints", "conic_constraints",
                 "ellipse_constraints", "control_spline_constraints", "fit_spline_constraints",
                 "curve_continuity", "freeform_tangency", "solver_components",
                 "solver_diagnostics", "solver_determination", "solver_redundancy", "solver_constraint_queries",
                 "dimension_edits", "point_targets", "wire_constraints", "link_refresh", "link_rebuild", "pattern_constraints", "pattern_instances",
                 "offset_associations", "offset_chains", "convex_offset_topology", "freeform_offsets", "freeform_chain_offsets",
                 "large_components", "sparse_recovery"),
        default="point_constraints",
    )
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args()
    observations = capture(arguments.target_dir.resolve(), arguments.probe)
    arguments.output.write_text(json.dumps(observations, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
