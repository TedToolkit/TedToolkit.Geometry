"""Run the native NVIDIA SMLib evaluator and write reference data for TUnit."""

import argparse
from hashlib import sha256
from importlib.metadata import version
import json
from pathlib import Path

import usd_brep


PIN = json.loads((Path(__file__).resolve().parents[2] / "smlib-pin.json").read_text(encoding="utf-8"))
CURVE_FIXTURES = Path(__file__).with_name("curves.json")
SURFACE_FIXTURES = Path(__file__).with_name("surfaces.json")


def sample_parameters(knots, subdivisions=16):
    samples = {knots[-1]}
    for start, end in zip(knots, knots[1:]):
        width = end - start
        samples.update(start + width * index / subdivisions for index in range(subdivisions))
        samples.update((start + width / 65536, end - width / 65536))
    return sorted(samples)


def capture_curves(curves):
    for spec in curves:
        knots = spec["knots"]
        curve = usd_brep.create_canonical_curve(
            [tuple(point) for point in spec["controlPoints"]],
            knots,
            spec["multiplicities"],
            weights=spec.get("weights"),
            degree=spec["degree"],
        )
        domain = curve.parameter_range()
        if tuple(domain) != (knots[0], knots[-1]):
            raise ValueError(f'{spec["id"]}: SMLib returned unexpected parameter range {domain}')

        for parameter in sample_parameters(knots):
            result = usd_brep.evaluate_curve(curve, parameter)
            yield {
                "curveId": spec["id"],
                "parameter": parameter,
                "point": result["point"],
                "derivative": result["tangent"],
            }


def make_surface(spec):
    points = [tuple(point) for point in spec["controlPoints"]]
    degree_u = spec["degreeU"]
    degree_v = spec["degreeV"]
    count_u = sum(spec["multiplicitiesU"]) - degree_u - 1
    count_v = sum(spec["multiplicitiesV"]) - degree_v - 1
    weights = spec.get("weights")
    match spec["nativeConstruction"]:
        case "bicubic":
            require_rejection(lambda: usd_brep.create_surface_from_points(points[:14], 2, 7))
            require_rejection(lambda: usd_brep.create_surface_from_points(points[:14], 7, 2))
            return usd_brep.create_surface_from_points(points, count_u, count_v)
        case "extrude":
            profile = usd_brep.create_canonical_curve(
                points[:count_v], spec["knotsV"], spec["multiplicitiesV"],
                weights=weights[:count_v], degree=degree_v,
            )
            return usd_brep.create_extrude_surface(profile, tuple(spec["extrusion"]))
        case "ruled":
            profiles = [
                usd_brep.create_canonical_curve(
                    points[column::count_v], spec["knotsU"], spec["multiplicitiesU"],
                    weights=weights[column::count_v], degree=degree_u,
                )
                for column in range(2)
            ]
            return usd_brep.create_ruled_surface(*profiles)
        case _:
            raise ValueError(f'Unknown native construction: {spec["nativeConstruction"]}')


def capture_surfaces(surfaces):
    for spec in surfaces:
        surface = make_surface(spec)
        knots_u, knots_v = spec["knotsU"], spec["knotsV"]
        if surface.u_domain() != (knots_u[0], knots_u[-1]) or surface.v_domain() != (knots_v[0], knots_v[-1]):
            raise ValueError(f'{spec["id"]}: SMLib returned unexpected UV domain {surface.uv_domain()}')

        for u in sample_parameters(knots_u, subdivisions=6):
            for v in sample_parameters(knots_v, subdivisions=6):
                point, du, dv = usd_brep.evaluate_surface_derivatives(surface, u, v)
                yield {"surfaceId": spec["id"], "u": u, "v": v, "point": point, "derivativeU": du, "derivativeV": dv}


def require_rejection(operation):
    try:
        operation()
    except RuntimeError:
        return
    raise ValueError("SMLib accepted an invalid input from an upstream regression case")


def check_upstream_rejections():
    # TestSmCreateCanonicalCurve rejects too few control points for the degree.
    require_rejection(
        lambda: usd_brep.create_canonical_curve(
            [(0, 0, 0), (1, 0, 0)], [0, 1], [4, 4], degree=3
        )
    )
    # TestSmCreateArc rejects a NaN parameter and a value past the end.
    arc = usd_brep.create_arc((0, 0, 0), 10, 0, 135)
    require_rejection(lambda: usd_brep.evaluate_curve(arc, float("nan")))
    require_rejection(lambda: usd_brep.evaluate_curve(arc, arc.parameter_range()[1] + 1))


def write_snapshot(fixture_path, destination, capture, actual_version):
    fixture_text = fixture_path.read_text(encoding="utf-8")
    fixtures = json.loads(fixture_text)
    samples = list(capture(fixtures))
    rows = ",\n".join("    " + json.dumps(sample, allow_nan=False) for sample in samples)
    document = (
        "{\n"
        f'  "usdBrepVersion": "{actual_version}",\n'
        f'  "sourceCommit": "{PIN["commit"]}",\n'
        f'  "fixturesSha256": "{sha256(fixture_text.encode("utf-8")).hexdigest()}",\n'
        f'  "samples": [\n{rows}\n  ]\n'
        "}\n"
    )
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(document, encoding="utf-8", newline="\n")
    print(f"Wrote {len(samples)} native samples from {len(fixtures)} fixtures to {destination}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--surface-output", type=Path)
    args = parser.parse_args()

    actual_version = version("usd-brep")
    if actual_version != PIN["wheelVersion"]:
        raise ValueError(f"Expected usd-brep {PIN['wheelVersion']}, found {actual_version}")

    check_upstream_rejections()
    write_snapshot(CURVE_FIXTURES, args.output, capture_curves, actual_version)
    if args.surface_output:
        write_snapshot(SURFACE_FIXTURES, args.surface_output, capture_surfaces, actual_version)


if __name__ == "__main__":
    main()
