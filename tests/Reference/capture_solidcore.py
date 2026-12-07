"""Run a historical geometry reference against its pinned SolidCore checkout."""

import argparse
import gzip
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "build"))
from solidcore_source import LEGACY_CHECKOUT as CHECKOUT, ROOT, read_pin, validate_legacy

MANIFEST = ROOT / "tests" / "Reference" / "SolidCore" / "Cargo.toml"
FIXTURES = {
    "boolean-provenance": {f"{case}-{entity}" for case in ("imprint", "imprint-identical", "imprint-opposed",
        "imprint-edge-contact", "imprint-point-contact", "imprint-partial", "imprint-partial-opposed", "imprint-sheet-overlap",
        "imprint-sheet-inset", "imprint-saddle-identical", "imprint-saddle-strip", "imprint-saddle-inset", "imprint-saddle-swapped",
        "imprint-saddle-parabolic",
        "imprint-disk-identical", "imprint-disk-inset", "imprint-disk-overlap",
        "transverse-union", "transverse-intersection",
        "transverse-difference", "coplanar-union", "coplanar-intersection", "coplanar-difference",
        "coplanar-reversed-intersection", "coplanar-reversed-difference", "coplanar-corner-intersection",
        "opposed-union", "opposed-union-reversed", "opposed-union-y", "opposed-union-z",
        "opposed-long-first", "opposed-long-second", "opposed-sparse-union", "opposed-difference",
        "opposed-crease-union", "opposed-mixed-crease-union",
        "opposed-partial-difference", "opposed-reverse-difference", "opposed-y-difference", "opposed-z-difference",
        "opposed-partial-union", "opposed-offset-union",
        "opposed-inset-union", "opposed-inset-difference",
        "rim-crease", "rim-crease-reversed", "rim-crease-sparse", "rim-frusta-crease", "rim-contact-difference",
        "rim-crease-walls", "rim-smooth-cylinder", "rim-smooth-cylinder-reversed", "rim-smooth-cone", "rim-smooth-annulus",
        "rim-smooth-cylinder-walls", "rim-smooth-equal",
        "rim-shifted-crease", "rim-shifted-crease-walls", "rim-shifted-crease-sparse", "rim-shifted-cylinder", "rim-shifted-cylinder-walls",
        "rim-shifted-cylinder-reversed", "rim-shifted-cylinder-reversed-walls", "rim-shifted-annulus",
        "contained-difference", "separate-union", "identical-union") for entity in ("faces", "edges", "vertices")}
        | {f"rim-shifted-{case}-edge-sites" for case in ("crease", "crease-walls", "crease-sparse", "cylinder",
           "cylinder-walls", "cylinder-reversed", "cylinder-reversed-walls", "annulus")},
    "brep-provenance": {"registration", "copy", "split", "merge", "coincident", "stitch-long-first", "stitch-short-first"}
        | {f"apex-{case}-{entry}" for case in ("frustum-start", "frustum-end", "cap-start", "cap-end",
           "sector-shrink", "sector-shrink-end", "sector-shrink-swapped", "sector-shrink-sparse", "sector-open")
           for entry in ("status", "faces", "edges", "vertices", "source-faces", "source-edges", "source-vertices")}
        | {f"trim-apex-{case}-{entry}" for case in ("oblique", "oblique-swapped", "twice-on-one-trim", "opened-hole",
           "enclosed-hole", "upper", "upper-swapped", "split-lobes")
           for entry in ("status", "faces", "edges", "vertices", "edge-samples", "source-faces", "source-edges", "source-vertices")}
        | {f"vertex-{case}" for case in ("original", "copy", "cut", "extracted", "offset", "gathered", "sewn", "cleanup-1", "cleanup-2")}
        | {f"cleanup-{case}-{entity}" for case in ("removed", "single-kept", "kept") for entity in ("faces", "edges")}
        | {f"{case}-{entity}" for case in ("remove-adjacent", "remove-opposite", "selection-original") for entity in ("faces", "edges")}
        | {f"selection-{case}-{stage}-stitch-{entity}" for case in ("adjacent", "closed")
           for stage in ("before", "after") for entity in ("faces", "edges")}
        | {f"{case}-{entity}" for case in ("extract-single", "extract-adjacent", "extract-adjacent-reversed", "extract-closed", "offset-adjacent")
           for entity in ("faces", "edges", "closed")},
    "wall-room": {"open-block-room", "open-block-no-witness", "all-open", "ball-room", "ball-no-witness", "invalid"},
    "planar-solid-shell": {"inward-closed", "inward-one-open", "inward-two-open", "outward-closed",
                            "outward-one-open", "outward-two-open", "no-room", "all-open", "invalid",
                            "oblique-inward", "oblique-outward", "inward-opposite-walls", "outward-opposite-walls"},
    "round-solid-shell": {"sphere-inward", "sphere-outward", "sphere-no-room", "sphere-open",
                           "cylinder-inward", "cylinder-outward", "cylinder-top-inward", "cylinder-top-outward",
                           "cylinder-both-inward", "cylinder-both-outward", "cylinder-side-inward",
                           "cylinder-side-outward", "cylinder-no-room",
                           *(f"history-cylinder{opening}-{sign}" for opening in ("", "-top", "-both", "-side")
                             for sign in ("inward", "outward"))},
    "capped-analytic-shell": {"frustum-top-inward", "frustum-top-outward", "frustum-closed-inward",
                              "frustum-both-outward", "dome-open-inward", "dome-open-outward",
                              "dome-closed-inward", "dome-closed-outward", "high-cap-open-inward",
                              "dome-flat-wall", "dome-no-room",
                              *(f"history-{case}" for case in ("frustum-top-inward", "frustum-top-outward",
                                  "frustum-closed-inward", "frustum-both-outward", "dome-open-inward",
                                  "dome-open-outward", "dome-closed-inward", "dome-closed-outward",
                                  "high-cap-open-inward", "dome-flat-wall"))},
    "selected-face-offsets": {"box-top-out", "box-top-in", "box-top-right", "box-all", "box-no-room",
                               "box-tiny", "box-duplicate", "box-empty-selection", "frustum-top-out",
                               "frustum-wall-in", "cylinder-wall-out", "step-close-up", "step-close-down",
                               "step-partial-up", "step-close-up-kernel"},
    "followed-face-rounds": {"top-out", "top-in", "side-out", "top-and-side",
                             "boss-out", "boss-in", "boss-in-deeper", "no-room",
                             *(f"{kind}-{case}" for kind in ("history", "origins")
                               for case in ("top-out", "top-in", "side-out", "top-and-side",
                                 "boss-out", "boss-in", "boss-in-deeper"))},
    "coplanar-face-steps": {"left-up", "left-down", "right-up", "small-left-up", "interior-up",
                             "interior-down", "adjacent-up", "disjoint-down", "both-up", "through-floor",
                             *(f"{kind}-{case}" for kind in ("history", "normalized-origins")
                               for case in ("left-up", "left-down", "right-up", "small-left-up",
                                 "interior-up", "interior-down", "adjacent-up", "disjoint-down", "both-up"))},
    "thin-feature-shells": {"square-pin", "round-pin", "two-pins", "mixed-pins", "low-pad",
                             "no-base-room", "thick-pin",
                             *(f"history-{case}" for case in ("square-pin", "round-pin", "two-pins", "mixed-pins",
                                 "low-pad", "thick-pin"))},
    "numeric-solvers": {"lu-regular", "lu-pivot-replacement", "lu-three", "eigensystem", "svd",
                         "newton", "newton-retry", "newton-periodic", "bisection", "brent-min", "brent-max"},
    "spatial-search": {"perspective", "projected-small", "projected-unit", "projected-large", "projected-reversed",
                       "traverse-intersect", "traverse-min", "traverse-max", "traverse-three",
                       "duplicate-maxima", "spatial-index", "spatial-grow", "spatial-extend-and-remove"},
    "surface-normal-crossings": {"plane-above", "plane-below", "plane-two", "trace-window", "plane-miss",
                                 "both-endpoints", "saddle-above", "saddle-below", "projected-overlap",
                                 "cylinder-ruling-overlap", "cone-ruling-overlap", "cone-ruling-swapped",
                                 "ruling-transverse", "ruling-miss"},
    "multivariate-and-solutions": {"cubic-analytic", "cubic-difference", "singular-jacobian", "initial-refused",
                                   "scaled-jacobian", "scaled-refused", "clamped-refused", "replay-refused",
                                   "jacobian-centered", "jacobian-one-sided", "jacobian-no-spacing", "clamp-periodic",
                                   "sort-value", "sort-parameters", "sort-tie", "sort-replace", "classify-range",
                                   "classify-point", "bound-duplicate"},
    "curved-branch-shells": {"thick-round", "shallow-round", "taper-round", "two-round",
                              "mixed-cavities", "taper-apex", "root-collapse",
                              *(f"history-{case}" for case in ("thick-round", "shallow-round", "taper-round",
                                  "two-round", "mixed-cavities", "taper-apex", "root-collapse"))},
    "pinched-curved-shells": {"widen-solo", "widen-gentle", "widen-steep", "widen-consumed",
                               "widen-with-pin", "widen-with-boss", "two-widen", "widen-point-throat",
                               "widen-shallow-base", "widen-overhang",
                               *(f"history-{case}" for case in ("widen-solo", "widen-steep", "widen-with-pin",
                                   "widen-with-boss", "two-widen", "widen-overhang"))},
    "circular-face-steps": {"disk-up", "disk-down", "two-disks-up", "two-disks-down",
                            "surround-up", "surround-down", "all-up", "disk-through-floor",
                            *(f"history-{case}" for case in ("disk-up", "disk-down", "two-disks-up",
                                "two-disks-down", "surround-up", "surround-down", "all-up"))},
    "curved-profile-face-steps": {"d-up", "d-down", "d-surround", "ellipse-up", "ellipse-down", "mixed-profile-up",
                                  *(f"history-{case}" for case in ("d-up", "d-down", "d-surround",
                                      "ellipse-up", "ellipse-down", "mixed-profile-up"))},
    "nested-profile-face-steps": {"ring-up", "ring-down", "center-up", "center-down", "nested-disk-up",
                                  "surround-center-up", "nested-surround-down", "three-boundaries",
                                  *(f"history-{case}" for case in ("ring-up", "ring-down", "center-up", "center-down",
                                      "nested-disk-up", "surround-center-up", "nested-surround-down", "three-boundaries"))},
    "sheet-thicken": {"parabola-in", "parabola-out", "two-spans", "symmetric", "rational", "trimmed-hole",
                      "split-plane", "closed-ring", "fold-refusal", "history-square", "history-symmetric-square",
                      "history-split-plane", "history-local-box", "history-shell-box-open", "history-shell-box-closed",
                      "history-shell-box-outward", "history-shell-sphere-inward", "history-shell-sphere-outward",
                      "history-local-frustum-cap", "history-local-frustum-wall", "history-local-cylinder-wall"},
    "freeform-face-offsets": {"natural-inward", "natural-outward", "two-spans", "trimmed-hole", "fold-refusal"},
    "certified-offset-fit": {"parabola-out", "parabola-in", "two-spans", "smooth-c0-join", "cylinder-out",
                             "cylinder-in", "kink-refusal"},
    "offset-regularity": {"cylinder", "parabola", "two-spline-spans", "clipped-parabola", "flat-pole", "septic-cylinder"},
    "offset-singularity": {"cylinder", "parabola", "two-spline-spans", "clipped-parabola"},
    "bernstein-surface": {"product-controls", "product-bounds", "elevation-controls", "sum-controls",
                          "square-samples", "extreme-degrees", "invalid", "vector"},
    "curve-on-supports": {"bounded-planes", "outside-plane-rect", "second-plane-gap", "cylinder-circle",
                           "cylinder-off-circle", "cone-circle", "near-apex", "axis-crossing", "net-seam",
                           "net-line", "fold", "fold-miss", "curved-net", "curved-offset"},
    "opening-trimmed-cones": {"lower-open", "upper-open", "lower-open-swapped", "lower-inset", "periodic-open"},
    "conical-apex-trim": {"oblique", "oblique-swapped", "twice-on-one-trim", "opened-hole", "enclosed-hole",
                         "upper", "upper-swapped", "split-lobes"},
    "trimmed-analytic-offsets": {"cone-triangle", "cone-triangle-shrink", "torus-hole", "torus-hole-swapped"},
    "toroidal-offset-limits": ({name + suffix for name in
                                 ("ring-horn", "ring-spindle", "ring-spindle-swapped", "sector-horn", "sector-spindle",
                                  "below-collapse-limit", "at-collapse-limit") for suffix in ("", "-body")}
                                | {"horn-ring-body", "spindle-ring-body", "outer-patch", "outer-patch-swapped",
                                   "axis-patch", "inner-regular-patch", "outer-periodic-patch", "axis-end-patch",
                                   "axis-ends-patch", "horn-patch"}),
    "existing-apex-and-ball-offset": {"start-inward", "end-inward", "start-outward", "end-outward",
                                      "start-inward-sheet", "end-inward-sheet", "start-outward-sheet", "end-outward-sheet",
                                      "ball-outward", "ball-inward", "ball-collapse"},
    "conical-apex-and-torus-offset": {"apex-start", "apex-end", "apex-swapped", "torus-expand", "torus-contract",
                                      "torus-swapped", "torus-collapse", "sphere-swapped"},
    "variable-round-and-cone-offset": {"law-wedge", "law-refusal", "law-forward", "law-reverse", "cone-flaring",
                                      "cone-narrowing", "cone-swapped", "cone-collapse"},
    "round-band-room-and-smooth-offset": {"box", "notch", "wedge-forward", "wedge-backward", "oblique", "curved-hole", "lean", "both-ends",
                                         "law", "smooth-sphere", "inner-cylinder", "inner-cylinder-reversed"},
    "exact-round-and-face-offsets": {"exact-adopt", "offset-top", "offset-corner", "copy-corner", "offset-cylinder",
                                     "offset-sphere", "offset-refusals", "split-stitch-measures"} |
                                     {f"history-{key}" for key in ("offset-top", "offset-corner", "copy-corner",
                                                                   "offset-cylinder", "offset-sphere", "split-stitch")},
    "offset-ruled-and-blend-definitions": {"segment", "corner-low", "corner-high", "rational-corner", "arc-apex",
                                           "refusals", "blend-definition"},
    "portable-blend-and-path": {"blend-g0", "blend-g3", "blend-mixed", "path-open", "path-start", "path-end",
                                 "path-capped", "path-miter", "path-open-profile"},
    "primitive-boundary-cases": {"seam-inward-negative", "seam-inward-positive", "before-collapse", "point-line-collapse",
                                 "after-collapse", "after-collapse-shell", "other-side-survives", "island-disappears", "neck-splits"},
    "boundary-blend-options": {"curved-g1", "curved-g2", "curved-g3", "start-cusp", "end-cusp", "both-cusps",
                               "tangent-factors", "natural-tangent", "automatic-opposed", "explicit-opposed", "ruled-dampened"},
    "primitive-blend-and-swung": {"blend", "blend-opposite", "blend-zero", "blend-corner", "blend-unrelated",
                                  "swung-periodic", "swung-double-periodic", "swung-turn", "swung-two-contacts"},
    "sector-solids": {"sphere", "quadrant-sphere", "cylinder", "cone", "top-apex", "base-apex", "torus", "horn",
                      "full-cone", "near-full-cone", "hollow-quadrant", "hollow-reflex",
                      "elliptic", "elliptic-open", "elliptic-apex", "refusals"},
    "swung-and-offset-profiles": {"swung-line", "swung-fallback", "swung-pairs", "offset-inset", "offset-outer",
                                  "offset-both", "offset-inset-shell", "offset-round-shell", "offset-negative", "offset-hole"},
    "primitive-solids": {"pyramid", "pyramid-moved", "sphere-default", "sphere-tight", "refusals"},
    "composite-curve-operations": {"square", "reversed-square", "opposite-normal", "edge-on", "nearly-edge-on",
                                   "tilted", "bow-tie", "round-profile", "transformed", "replacement", "offset-classification"},
    "surface-tangent-field": {"plane-field", "curved-field", "adjacent", "flags",
                              "data-ascii", "data-le", "data-be", "ascii", "le", "be"},
    "rational-conic": {"ellipse", "hyperbola", "parabola", "line", "flat-ellipse", "flat-hyperbola", "vertical-ellipse",
                       "hyperbola-implicit", "ellipse-invert", "hyperbola-invert", "ellipse-knots",
                       "ellipse-pair", "placed-pair", "hyperbola-line", "line-parabola", "parabola-native-polynomial",
                       "data-conic-ascii", "data-conic-le", "data-conic-be", "conic-ascii", "conic-le", "conic-be"},
    "step-edge-parameters": {"arc-forward", "arc-reverse", "seam-forward", "seam-reverse", "circle-full",
                             "circle-full-reverse", "circle-two-equal", "ellipse", "gaps", "line",
                             "line-reverse", "line-mismatch", "parabola", "hyperbola", "spline", "rational",
                             "closed-from-seam", "closed-from-seam-reverse", "closed-to-seam", "closed-to-seam-reverse",
                             "closed-full", "closed-full-reverse", "closed-internal-reverse", "refusals"},
    "tessellation-surface-chart": {
        "plane", "plane-points", "cylinder", "empty-height", "cone", "sphere", "torus-phase",
        "spline", "rational", "placed-profile-first", "placed-angle-first",
    },
    "tessellation-diagnostics": {"pole-report-2", "pole-report-4", "edge-depth", "edge-chord-depth", "edge-nodes"},
    "partial-tessellation": {"box", "shifted-trim", "bad-shared-edge", "bad-wire", "bad-wire-projective", "bad-box"},
    "planar-trim-extension": {"bottom", "right", "top", "left", "through", "through-miss", "through-inside",
                              "trapezoid", "crossed", "arc", "parallel", "curved-through", "tangent-link",
                              "hole", "closed-circle", "spline-fit", "invalid-distance"},
    "sheet-extension": {"plane", "cylinder-height", "cylinder-sweep", "cylinder-tangent", "cylinder-curvature",
                        "cylinder-full", "cylinder-too-far", "sphere-pole", "sphere-too-far", "spline-natural",
                        "spline-tangent", "spline-curvature", "spline-too-small", "plane-merged-left", "plane-merged-right",
                        "plane-merged-seam", "grid-arch-left", "grid-arch-right", "grid-inner-seam", "grid-rate-left",
                        "grid-rate-right", "grid-rate-low", "grid-rate-tiny", "sphere-pole-thickness",
                        "mixed-arc", "mixed-right", "mixed-left", "mixed-bottom", "mixed-taper", "mixed-outer",
                        "mixed-seam", "mixed-tiny"},
    "outline-contact": {"loop-chain", "loop-cycle", "loop-wrong-side", "loop-period-apart", "loop-mixed", "note-joined", "note-left", "note-chain",
                        "outline-pinch", "outline-vertex", "outline-seam", "outline-edge", "outline-edge-miss",
                        "outline-edge-reach", "outline-edge-miss-reach"},
    "periodic-seam-sampling": {"cylinder", "swapped", "split-hole", "lifted-hole", "curved-meridian", "node-cap", "two-turns"},
    "section-blend": {"linear", "g1", "g2", "g3", "four", "five", "body", "moved", "points", "turns", "closed",
                      "invalid-crown", "coincident", "zero-leave", "plane-chain", "plane-reversed-chain", "plane-outward",
                      "normal-leave", "near-normal-leave", "disjoint-chain", "spline-chain", "spline-outward",
                      "box-projected", "box-outward", "no-common-face", "birail-strip", "birail-scale", "birail-stretch",
                      "birail-curved", "birail-rational", "birail-spatial", "birail-closed", "rail-frustum", "rail-two-guides",
                      "rail-hollow", "rail-diagonal", "rail-wire-limit", "control-helix", "control-helix-grid",
                      "control-parallel", "control-upright", "control-corner", "control-corner-grid", "control-one-guide",
                      "control-two-guides", "control-rail-corner", "control-frustum", "control-railed-body",
                      "control-twisted-end", "control-profile-kink", "control-body-refusals", "control-arc-body",
                      "control-helix-body", "skin-stacked", "skin-shifted", "skin-start", "skin-end", "skin-sheet",
                      "skin-hollow", "skin-cylinder", "skin-refusals", "flat-wall-tilted-rational", "flat-wall-bowed-rational",
                      "flat-wall-loft-stacked", "flat-wall-loft-shifted", "flat-wall-sweep-straight", "flat-wall-sweep-arc",
                      *(f"sketch-plane-{name}" for name in ("xy", "xz", "yz", "top", "front", "right", "unknown", "spaced", "empty", "unicode")),
                      *(f"extrusion-{name}" for name in ("long-direction", "oblique", "draft-up", "draft-down", "draft-reversed",
                        "draft-open", "draft-across", "draft-near-normal", "zero-axis", "zero-distance", "negative-distance", "short-cubic")),
                      *(f"extrusion-{scale}-{loop}-strip" for scale in ("tiny", "short", "small") for loop in ("closed", "open")),
                      *(f"extrusion-{name}" for name in ("tangent-outward", "extend-outward", "tangent-uncapped", "extend-spline-line",
                        "extend-lean", "tangent-ridge", "extend-apex", "tangent-wedge", "extend-wedge", "ridge-at-far-end",
                        "sub-tolerance-ridge", "ridge-over-tolerance", "ridge-to-apex", "freeform-corner", "chamfer-outward")),
                      *(f"extrusion-{name}" for name in ("half-disc-extend", "half-disc-tangent", "half-disc-inward",
                        "half-disc-down", "half-disc-open", "tangent-bar", "major-arc-20", "major-arc-30",
                        "quarter-arc", "circular-wall-closes", "quarter-apex-tangent", "quarter-apex-extend",
                        "quarter-apex-down", "quarter-apex-sheet", "quarter-apex-at-far-end", "acute-sector-apex",
                        "obtuse-sector-apex", "clipped-sector-apex", "half-disc-apart")),
                      *(f"loft-circle-{name}" for name in ("leading-circle", "reflected-plane", "non-star-loop", "bezier-conic-lead",
                        "point-provenance", "circle-tie", "one-circle", "overlap", "segment-limit", "empty")),
                      *(f"loft-pair-{name}" for name in ("straight-split", "tilted", "back-facing", "phase", "carry-cubic",
                        "carry-conic-twice", "curved-direct", "circle-between", "round-tip", "minimum-edge",
                        "limit", "banded-smooth", "banded-corners")),
                      *(f"loft-apex-{name}" for name in ("square", "below-reversed", "concave-tilted", "small-gap", "refusals")),
                      *(f"face-sweep-{name}" for name in ("box-section", "box-project-down", "box-project-up", "refusals",
                        "hole-project", "hole-section", "hole-drop", "inside-hole-project", "inside-hole-drop", "cylinder-drop")),
                      *(f"profile-sheet-{name}" for name in ("uneven", "merged", "band", "diamond", "kink", "rephased", "near-knot", "fixed-vertex", "interior-pole")),
                      *(f"profile-loft-{name}" for name in ("square", "circles", "hollow", "warped", "open", "unequal", "refusals",
                        "fixed-vertex", "fixed-edge", "collapsed-rim")),
                      *(f"profile-station-{name}" for name in ("prism", "scaled", "shear", "open", "joined", "refusals",
                        "joined-hollow", "joined-hollow-regions")),
                      *(f"natural-faces-{name}" for name in ("interior-v", "interior-u", "partial-pole", "horn", "ring")),
                      *(f"standalone-{name}" for name in ("ruled-near", "ruled-rational", "ruled-u", "skin-two", "skin-rational", "skin-refusals",
                        "planar-tilted", "planar-annulus", "planar-islands", "planar-refusals",
                        "bilinear", "extrusion-v", "extrusion-u", "extrusion-refusals")),
                      *(f"curve-blend-{name}" for name in ("g0", "g1", "g2", "arc-to-line", "line-to-arc", "stationary-g0", "refusals")),
                      "polyline-plane-crossing", "polyline-plane-tilted", "polyline-plane-single", "loft-section-facing",
                      *(f"conic-patch-{name}" for name in ("full-cylinder", "frustum", "top-apex", "base-apex", "refusals")),
                      *(f"spiral-{name}" for name in ("adaptive", "fixed-right", "fixed-left", "two-sites", "apex", "limit",
                        "refusals", "world-helix")),
                      *(f"boundary-{name}" for name in ("quad-lines", "quad-splines", "triangle", "octant", "ruled",
                        "ruled-reversed", "ruled-distinct-knots", "quad-small-gap", "sheet-refusals", "fan-kernel-checks")),
                      *(f"boundary-fan-{name}{suffix}" for name in ("flat", "saddle", "translated", "triangle")
                        for suffix in ("", "-certificate")),
                      *(f"gordon-{name}{suffix}" for name in ("bilinear", "translated", "cubic", "multi-span", "deck", "deck-coarse")
                        for suffix in ("", "-bound")),
                      "gordon-bilinear-sheet", "gordon-translated-sheet", "gordon-refusals",
                      *(f"basis-extrema-{name}" for name in ("linear", "asymmetric", "multiple")),
                      *(f"basis-jet-{name}" for name in ("start", "left", "right", "end")),
                      "basis-batch-left", "basis-batch-right", "basis-plan-first", "basis-plan-second",
                      "basis-plan-rescaled", "basis-plan-near", "basis-merge", "basis-increase", "basis-advanced-refusals",
                      "scalar-curve-quadratic", "scalar-curve-break", "scalar-curve-unclamped",
                      "scalar-surface-bilinear", "scalar-surface-breaks",
                      *(f"scalar-edit-{name}" for name in ("refine", "first", "second", "refusals")),
                      *(f"scalar-product-{name}" for name in ("multi", "smooth", "rescaled", "constant", "numerator", "homogeneous")),
                      *(f"bezier-{name}" for name in ("basis", "weights", "scalar-product", "elevated", "split-left", "split-right",
                        "reduce-odd", "reduce-even", "continue-start", "continue-end", "reflect-start", "reflect-end", "continue-high", "lengths")),
                      *(f"bezier-strip-{operation}-{axis}" for operation in ("continue", "reflect", "elevate") for axis in ("u", "v")),
                      *(f"surface-edit-{kind}-{name}" for kind in ("poly", "rational") for name in (
                        "refined", "split-u-low", "split-u-high", "split-v-low", "split-v-high", "extract", "iso-u", "iso-v",
                        "patch-00", "patch-01", "patch-10", "patch-11", "elevated-u", "elevated-v", "restored", "removals", "residuals")),
                      *(f"surface-edit-compatible-{axis}-{index}" for axis in ("both", "u", "v", "near") for index in (0, 1)),
                      "surface-edit-protected", "surface-edit-unconstrained", "surface-edit-refusals",
                      *(f"homogeneous-edit-{name}" for name in ("refined", "split-u-lower", "split-u-upper", "split-v-lower", "split-v-upper",
                        "elevate-u", "elevate-v", "reverse-u", "reverse-v", "extract", "fixed-u", "fixed-v", "fixed-boundary",
                        "patch-00", "patch-01", "patch-10", "patch-11", "swap", "reparam")),
                      *(f"projective-edit-{name}" for name in ("numerator", "weight", "roundtrip", "polynomial", "refined", "fractional",
                        "samples", "end-weights", "equal-weights", "refusals")),
                      *(f"spline-geometry-{name}" for name in ("closest", "boundary", "limited", "empty", "wrapped", "knot-seed", "lengths",
                        "polyline-line", "polyline-arc", "polyline-cubic", "polyline-relative")),
                      *(f"proportion-{name}" for name in ("line", "straight", "cubic-end", "cubic-start", "hook-small", "hook-large",
                        "arc-start", "arc-end", "refusals")),
                      *(f"extension-{name}" for name in ("natural", "linear", "proportion")),
                      *(f"normal-jet-{name}" for name in ("plane", "saddle", "cylinder", "fold-left", "fold-right", "singular")),
                      *(f"advanced-{name}" for name in ("homogeneous-left", "homogeneous-right", "homogeneous-zero", "equal-chords",
                        "acceleration", "offset-arc", "offset-parabola", "curve-tangent", "curve-reflection", "curve-natural",
                        "swung", "translated", "grid-rational", "grid-pole", "surface-tangent", "surface-reflection", "surface-natural",
                        "surface-ruled", "skin-u", "skin-v")),
                      "closed-skin-u", "closed-skin-v", "closed-skin-u-knots", "closed-skin-v-knots", "staged-tangent-u",
                      "staged-reflection-v", "staged-rational-u", "offset-partials-positive", "offset-partials-negative",
                      "derivative-strip-left", "derivative-strip-top", "derivative-strip-mismatch", "spine-skin-none", "spine-skin-ends",
                      "spine-skin-all", "offset-line", "offset-arc-quadratic", "offset-arc-quartic", "offset-arc-quintic",
                      "offset-free-inherited", "offset-free-inherited-tangent", "offset-free-chord", "offset-free-uniform",
                      "offset-free-centripetal", "offset-curve-refusals", "offset-surface-plane", "offset-surface-plane-refit",
                      "offset-surface-free", "offset-sliver-u", "offset-sliver-v", "offset-explicit-degrees",
                      "offset-insufficient-grid-budget", "offset-extrusion-long-u", "offset-extrusion-short-v",
                      "offset-extrusion-oblique-v", "offset-cylinder-u", "offset-cylinder-v",
                      *(f"surface-fit-{name}" for name in ("uniform-sites", "chord-sites", "centripetal-sites", "collapsed-axis",
                        "single-axis", "explicit-net", "homogeneous-net", "scalar-net", "scalar-eval", "plane", "freeform", "ruled", "refusals",
                        "homogeneous-chord-sites", "homogeneous-centripetal-sites", "homogeneous-automatic", "weight-only-axis",
                        "ordered-bicubic", "ordered-custom", "bicubic-controls", "bilinear-controls", "ordered-refusals")),
                      *(f"polynomial-fit-{name}" for name in (
                          "table", "refusals", "quadratic-3", "quadratic-4", "cubic-4", "cubic-5", "quartic-5", "quartic-6",
                          "wrapped", "full", "endpoints", "inherited", "chord", "tangent", "linear", "uniform", "centripetal",
                          "signed", "zero-weight", "zero-weight-native-status", "planar-signed", "planar-dimension")),
                      *(f"nurbs-segment-distance-{name}" for name in
                        ("inside", "before", "after", "on-end", "short", "equal-threshold", "point", "zero-threshold")),
                      *(f"spatial-line-{name}" for name in
                        ("plane-inside", "plane-outside", "plane-unbounded", "plane-endpoint", "parallel", "near-parallel",
                         "project-inside", "project-outside", "project-unbounded", "skew", "cross", "outside", "pair-parallel",
                         "plane-projection", "refusals")),
                      *(f"curve-ruling-{name}" for name in
                        ("cross", "start", "end", "near", "opposite", "wrapped", "reverse", "rational", "pole")),
                      *(f"plan-basis-{name}" for name in ("degree-zero-left", "degree-zero-right", "repeat-left",
                        "repeat-right", "outside", "collapsed", "interior", "active", "active-end")),
                      *(f"plan-partials-{name}" for name in ("plane", "rational", "periodic", "revolved", "swapped",
                        "curve", "line", "line-left", "line-right", "line-refusals")),
                      *(f"iges-{name}" for name in ("curve-equal", "curve-trim", "curve-junk", "curve-repair", "curve-overfull",
                        "curve-planar", "surface-trim", "surface-repair", "refusals")),
                      *(f"canonical-{name}" for name in ("trim", "default", "planar", "huge-tail", "ignored-tail",
                        "surface-trim", "surface-unit", "refusals")),
                      *(f"portable-spline-{name}" for name in ("uniform", "chord", "centripetal", "repeat",
                        "compat-first", "compat-second", "continuity", "refusals")),
                      *(f"portable-offset-{name}" for name in ("horizontal", "vertical", "circle", "collapse", "spline",
                        "ellipse", "refusals")),
                      *(f"portable-loops-{name}" for name in ("touching", "collapsed", "mixed", "refusals")),
                      *(f"end-fit-{name}" for name in ("uniform", "chord", "centripetal", "no-free", "repeated", "refusals")),
                      *(f"affine-spline-{name}" for name in ("rational", "polynomial", "refusals"))},
    "boundary-chord-events": {
        "near-end-crossings", "endpoint-touch", "coincident-spatial", "collinear-overlap", "self-crossing",
        "wrapped-cylinder", "lifted-cylinder", "regular-cylinder", "collapsed-cone",
    },
    "tessellation-pole-ranges": {
        "near-apex", "far-apex", "near-rim", "far-rim", "near-corner", "far-corner", "zero-speed",
        "wrapped", "wrapped-off", "invalid",
    },
    "structured-mesh-sag": {"curved", "settled", "budget", "flip-left", "flip-right", "held", "pole"},
    "face-refinement-reports": {"budget-met", "budget-exceeded", "missing-shared-probes", "oversize-square", "oversize-strip", "below-cap"},
    "nurbs-mesh-refusals": {"valid", "empty", "short", "nonfinite", "tolerance", "collapsed-hole", "overlap"},
    "dense-nurbs-mesh": {"nurbs-trim-dense"},
    "record-queries": {"uv-linear", "uv-unclamped", "uv-rational", "uv-empty", "uv-constant",
                       "face", "edge", "copied-edge", "different-support", "point", "near", "disjoint", "void"},
    "material-parts": {"stock", "island", "nested", "nested-reversed", "empty", "owned-lower",
                       "compound", "compound-reversed", "compound-empty", "compound-wire-only", "invalid-selections"},
    "body-topology-order": {"box", "edge", "point", "apart", "same-shell"},
    "native-binary-brep": {"tagged", "point", "point-resized", "box", "cylinder", "invalid"} |
                          {f"exact-history-{key}" for key in ("substitute", "renumber", "compose", "profile", "shared", "refusals")},
    "native-exact-analytic": {"line", "chord", "point", "line-refused", "chord-refused", "point-refused"},
    "rational-round-sections": {f"{case}-{index}" for case in ("sphere-cylinder", "sphere-cone", "cylinder-cone", "cone-cone")
                                for index in range(16)} |
                               {f"{case}-{index}" for case in ("hyperbola", "parabola", "full-ellipse") for index in range(2)},
    "native-rational-chamfer": {"chamfer-ridge", "equal", "unequal", "crossing", "equal-inserted", "unequal-inserted", "crossing-inserted"},
    "native-circular-chamfer": {"cylinder-ridge", "hollow-inner-ridge", "concave-boss-ridge", "frustum-ridge", "fold"} | {
        f"{case}{suffix}" for case in ("equal", "unequal", "angle", "chord", "inner", "boss", "frustum")
        for suffix in ("", "-inserted")
    },
    "knife-chamfer": {"tip-ridge", "split-tip-ridge", "limits", "empty", "other-sizes"} | {
        f"{case}{suffix}" for case in ("small", "ordinary", "deep", "overflow", "retry")
        for suffix in ("", "-volume", "-inserted")
    },
    "knife-chamfer-dimple": {"dimple-ridge", "dimple-refused"} | {
        f"{case}{suffix}" for case in ("dimple-small", "dimple-retry", "dimple-partial", "dimple-overflow")
        for suffix in ("", "-inserted")
    },
    "project-and-trim": {
        f"side-{name}" for name in ("left", "right", "reverse-axis", "end", "beyond", "before", "on",
                                    "collapsed", "closed-corner", "closed-shift", "closed-edge")
    } | {f"{mode}-{shape}-inserted" for mode in ("keep", "delete", "split") for shape in ("line", "disc")} | {
        "keep-two-sheets-inserted", "split-two-sheets-inserted",
    },
    "projected-slits": {
        f"{name}-{suffix}"
        for name in ("anchored-left", "anchored-right", "anchored-reversed", "anchored-remove",
                     "pentagon-left", "pentagon-right", "detached-split", "detached-keep")
        for suffix in ("slits", "inserted")
    },
    "model-space-surface-trims": {"outer-inserted", "holed-inserted", "off-support"},
    "creased-surface-trims": {
        f"{name}-{suffix}" for name in ("u-crossing", "u-holed", "u-hole-left", "v-crossing", "u-miss")
        for suffix in ("crease", "inserted")
    },
    "projected-surface": {"keep", "remove", "split"},
    "periodic-surface-trims": {"away", "crossing", "single-side-hole", "crossed-hole"},
    "extrusion-plane-slabs": {"folded", "rational", "overlap", "rotated-window", "short-sweep"},
    "coons-face-twists": {"mean", "left-and-right", "bottom-and-top", "left-only", "left-and-top", "all-faces"},
    "coons-corner-refinement": {f"{case}-{kind}" for case in ("curved", "graded", "flat")
                               for kind in ("ordinary", "face-sided")},
    "supported-corner-fan": {f"{case}-{i}" for case in ("planar", "saddle", "mixed-support-senses", "reversed-edge-storage")
                             for i in range(5)},
    "eased-corner-fan": {"ordinary-first", "ordinary-second", "retained-first", "retained-second"},
    "prepared-corner-closure": {"square-and-pentagon"},
    "prepared-triangle-corner": {"scalene", "symmetric", "rail-edge", "rail-join", "end-vertex", "face-supported"},
    "prepared-mixed-corner": {"straight", "curved"},
    "mixed-corner-side-roles": {"sharp-notch", "tangent-seam"},
    "mixed-corner-support-extension": {f"{case}-{kind}" for case in ("sharp-notch", "tangent-seam")
                                        for kind in ("radius", "distance", "variable", "reversed")},
    "mixed-corner-rail-intersection": {"line", "cylinder", "outside-trim", "off-face", "two-branches"},
    "mixed-corner-rail-crossings": {"radius-2", "radius-5"},
    "mixed-corner-rail-predictor": {"short-arc"},
    "mixed-corner-executive-roles": {"sharp-notch"},
    "mixed-corner-rim-topology": {"radius-2", "radius-5"},
    "mixed-corner-unequal-radii": {"radius-2-5", "radius-5-2"},
    "mixed-corner-curved-cap": {"curved-cap"},
    "mixed-corner-tangent-side": {"half", "one", "two", "four"},
    "seeded-plane-section": {"uneven", "off-plane", "wrong-direction", "ends-on-both", "parabola", "reversed-parabola",
                             "coincident", "cylinder-seam", "cylinder-long"},
    "selected-surface-sections": {"circle-positive", "circle-negative", "circle-refusal", "longest", "reference", "reverse", "short-tail"},
    "round-rail-stations": {"split-off", "no-wrap", "merged-end", "authored-seam", "spatial-seam", "open-extension"},
    "section-preparation": {"upper-cap", "lower-cap", "one-leg-cap", "empty-cap", "open", "cross-chart", "closed", "tangent"},
    "trace-chart-preparation": {"closed-retries", "open-retries", "multi-patch", "clipped-patch", "closed-patch", "weight-mismatch", "pole-patch"},
    "rebuilt-round-rails": {"open-wedge", "curved-seam", "flush-wedge"},
    "rebuilt-round-sheets": {"straight-skin", "bowed-skin", "tip-start", "tip-end"},
    "transverse-cone-round-end": {"narrowing", "widening"},
    "variable-round-side-curve": {"4-0", "0-4", "4-2", "2-4", "2-0", "0-2", "8-4", "4-8", "4-half", "half-4"},
    "seam-angle-enclosure": {"planes", "quadratic", "half-reversed-sides", "turn-together", "above-limit",
                             "exhausted-budget", "triangle-apex", "curved-apex", "offset-interior", "offset-domain-edge",
                             "rational-span-seam", "rational-clipped-seam", "competing-lower", "competing-upper",
                             "near-lower-sheet", "near-upper-sheet",
                             "box-edge", "zero-interval"},
    "extrusion-plane-monotone": {"rational-caps", "rational-clipped", "reversed-rotated", "short-flat",
                                 "long-flat", "disconnected-window", "mixed-contact", "offset-small", "offset-unit",
                                 "offset-large", "short-edge"},
    "step-protocol": {"ap203-legacy", "ap203-second", "ap203-interim", "ap214", "ap214-class2",
                      "ap242-first", "ap242-second", "ap242-third", "ap242-fourth", "ap242-fourth-alias",
                      "first-known", "missing-edition", "unknown-edition", "overflowing-arc", "unclosed", "negative-zero",
                      "unknown", "empty", "blank", "last-allowed", "over-schema-limit", "over-arc-limit", "long-unicode"},
    "native-sized-chamfer": {"box-ridge", "cylinder-ridge", "tilted-ridge", "box-supports", "cylinder-supports", "tilted-supports",
                             "box-setbacks", "box-chord", "box-angle-too-large", "cylinder-plane-angle", "cylinder-wall-angle",
                             "tilted-unfold", "tilted-chain", "tilted-chain-mixed",
                             "box-setbacks-points", "box-chord-points", "cylinder-plane-angle-points", "cylinder-wall-angle-points"},
    "native-exact-canal": {"conic", "conic-swapped", "conic-pair", "nodal-quartic", "conic-refused", "conic-swapped-refused",
                           "conic-pair-refused", "nodal-quartic-refused", "conic-form-refused", "conic-swapped-form-refused",
                           "conic-pair-form-refused", "nodal-quartic-form-refused", "offset-axis-anchor", "conic-ridge", "conic-pair-ridge",
                           "nodal-quartic-ridge", "conic-inserted", "conic-pair-inserted", "nodal-quartic-inserted",
                           "nodal-quartic-cap-ribs"},
    "native-geometry-import": {"sphere", "cone", "torus", "placed", "ellipse", "intersection", "intersection-zero",
                               "rim-round", "rim-round-refused", "invalid-geometry", "procedural-chamfer",
                               "procedural-chamfer-refused", "procedural-equal-area", "procedural-radius-law"},
    "trimmed-face-pieces": {
        "cross", "junction", "boundary-only", "untouched-hole", "flat-disc", "ellipse-chart", "thin-ring",
        "two-collars", "overlapping-collars", "concave-refusal",
    },
    "trimmed-face-traces": {
        "convex", "reflex", "invalid-metric", "one-hole", "head-on", "crossing",
        "offset-unsnapped", "offset-snapped", "prior-stop",
    },
    "trimmed-face-grid": {
        "disc", "hole", "hole-traces", "hanging-nodes", "open-trace", "snapped-traces", "concave", "empty",
    },
    "coons-face-grid": {
        "trapezoid", "trapezoid-reversed", "transition", "refine", "limit", "extra-corner",
        "explicit-corners", "best-corners", "fold", "pole",
    },
    "structured-face-grid": {
        "single-center", "multi-cell", "dense-boundary", "reversed-rotated", "pole-side", "folded-grid",
        "strip-u", "strip-cross-sampled", "strip-v", "strip-exact", "strip-below", "strip-above",
        "pentagon", "backtracking-side", "thin", "midpoint",
    },
    "surface-grid-subdivision": {
        "cylinder-turn", "cylinder-axis", "cylinder-side", "cylinder-facet", "cylinder-coarse", "tiny-facet",
        "quarter-inside", "quarter-rounding", "exact-ends", "line-cap", "anchors",
        "diagonal-saddle", "side-saddle", "length-saddle", "pole-chord", "pole-facet",
    },
    "geometry-labels": {
        "domain-plane", "domain-cylinder", "domain-cone", "domain-negative-cone", "domain-narrow-cone", "domain-zero-cone",
        "domain-sphere", "domain-torus", "domain-spindle", "domain-ball", "domain-spline", "domain-placed-profile-first",
        "domain-placed-angle-first", "domain-placed-ellipse", "curve-line", "curve-circle", "curve-polyline",
        "curve-intersection", "edge-circle-seam", "edge-ellipse-seam", "edge-full-turn", "edge-native-chart",
        "edge-zero-weight", "turn-cylinder-out", "turn-cylinder-in", "turn-cone-out", "turn-sphere-in",
        "turn-ball-out", "turn-torus-inner", "turn-torus-axis", "turn-plane-label", "turn-zero-normal", "turn-no-form",
        "turn-narrow-in", "turn-spindle-out",
        "placed-point-placed-profile-first", "placed-point-placed-angle-first",
    },
    "hollow-cylinder": {"primitive", "body", "mesh"},
    "setback-scale": {"unequal", "half-size", "room-limited", "same-station", "certifies-first", "blocked", "concave", "executive"},
    "setback-hahn": {"noncircular", "circular-g2-planes", "g2-record"}
    | {f"{case}-{key}" for case in ("eased", "circular", "recharted")
       for key in ("cycle", *(f"input-{i}" for i in range(3)), *(f"patch-{i}" for i in range(6)))},
    "setback-kept-faces": {"cycle", "planes", "accepted", "past-z-plane-rails", "past-x-plane-rails", "past-y-plane"}
    | {f"{kind}-{i}" for kind in ("round", "station") for i in range(3)}
    | {f"patch-{i}" for i in range(6)},
    "setback-definition": {"fill", "planes", "rebuild", "containment"}
    | {f"round-{i}{suffix}" for i in range(3) for suffix in ("", "-settings")}
    | {f"patch-{i}" for i in range(6)},
    "setback-solid": {f"{name}-{value}" for name in ("box", "unequal") for value in ("solid", "patch-loops")}
    | {f"{name}-patch-{i}-corners" for name in ("box", "unequal") for i in range(3)},
    "setback-g2-solid": {f"{name}-{key}" for name in ("equal-area", "fixed-weight", "automatic")
                         for key in ("solid", "patch-loops", "mesh", *(f"patch-{i}-corners" for i in range(3)))},
    "setback-ease": {"outside", "overlap", "full-weight-conflict", "domain-mismatch"}
    | {f"{name}-{key}" for name in ("falling", "rising", "both", "swapped", "polynomial", "empty")
       for key in ("source", "target", "result")},
    "setback-eased-solid": {"eased-solid", "eased-patch-loops"} | {f"eased-patch-{i}-corners" for i in range(3)}
    | {f"eased-round-{i}{suffix}" for i in range(3) for suffix in ("", "-settings")}
    | {f"eased-fill-{i}" for i in range(6)},
    "setback-curved-boundary": {f"{case}-{key}" for case in ("d-prism", "knife-edge", "d-pocket", "d-prism-named",
                                                           "shallow-d-prism", "bored-d-prism", "sphere", "countersink")
       for key in ("tolerance", "cycle", "degree", *(f"{kind}-{i}" for kind in ("face", "settings", "input") for i in range(3)),
                   *(f"patch-{i}" for i in range(6)))} |
       {f"{case}-{key}" for case in ("d-prism", "knife-edge", "d-pocket", "d-prism-named", "shallow-d-prism", "bored-d-prism")
        for key in ("closed", "stations")} | {"shallow-d-prism-rail-limit"},
    "setback-rail-limits": {"past-rails", "past-guide", "source-edge-tolerances"},
    "setback-face-limits": {"spring-leaves", "spring-leaves-edge-tolerances", "piece-holds-edge", "piece-holds-edge-edge-tolerances"},
    "setback-short-limits": {"rails-cross", "concave-fill", "source-edge-tolerances"},
    "setback-conical-preparation": {f"cone-frustum-{key}" for key in (
        "edge-tolerances", "stations", "tolerance", "cycle", "degree",
        *(f"{kind}-{i}" for kind in ("face", "settings", "input") for i in range(3)),
        *(f"patch-{i}" for i in range(6)))},
    "setback-conical-insertion": {"cone-frustum-insertion-closed"},
    "setback-spherical": {"sphere-edge-tolerances", "sphere-insertion-stations", "sphere-insertion-closed", "sphere-insertion-face-areas"},
    "vector2d": {"arithmetic", "ordinary", "orthogonal", "opposed", "snap-aligned", "snap-opposed", "tiny", "threshold",
                 "distance", "comparison", "division"},
    "plane-height": {"planes", "faces", "sections", "departures"},
    "parameter-box": {"mixed", "tolerance", "without-counts", "short-input"},
    "axial-section": {"cylinder", "cone", "sphere", "torus", "tilted-axis", "miss"},
    "step-matrix": {"identity-inverse", "translation-product", "default-placement", "tilted-placement",
                    "fallback-placement", "nonuniform", "shear", "shear-inverse", "small-inverse", "product", "refusals"},
    "step-assembly-placement": {"structure", "instances", "placements", "refusals"},
    "planar-import": {"chords", "ellipse", "scaling", "anchor"},
    "step-unlisted": {"roots", "bodies"},
    "step-file-import": {"bodies", "failures", "face-origins"} |
                        {f"topology-{key}" for key in ("bodies", "shells", "faces", "edges", "vertices",
                                                       "failures", "assembly", "dangling", "units")} |
                        {f"file-{key}-{case}" for key in ("units", "skipped", "unit-diagnostics", "pcurve-diagnostics",
                                                          "face-charts", "pcurves") for case in ("multiple", "single", "none")} |
                        {f"spatial-{key}" for key in ("bodies", "failures", "rational-sample", "faces", "edges", "polygon-edges", "vertices")} |
                        {f"mapping-{case}-{key}" for case in ("shared", "recovered", "source-fallback")
                         for key in ("bodies", "failures", "faces", "edges", "diagnostics", "shared-line")},
    "floating-expansion": {"decimal-cancel", "lost-unit", "commuted-product", "scaled", "dot", "cross-x", "cross-y",
                           "cross-z", "dependent", "near-dependent", "lowest-product", "range"},
    "step-recovery": {"cavity", "oriented", "underlying", "skip-unknown", "unused-id", "open-as-sheets", "omit-outer-shell", "omit-all-faces",
                      "closed-as-sheets", "ordinary-refusals", "unknown-faces", "oriented-faces", "diagnostics"},
    "affine-curve-bounds": {"left-limit", "right-knot", "end-knot", "unequal-interior", "outside", "equal-weight",
                           "line", "reversed-line", "segment-jet", "line-jet", "reversed-jet", "signed-products"},
    "projected-face-maximum": {"plane", "zero-slack", "tilted", "tie"},
    "point-identity": {"sparse", "no-budget", "translated", "translated-budget", "permuted", "duplicates",
                       "invalid-tolerance", "different-length", "too-many", "nonfinite-point", "overflow",
                       "overflow-competitor", "outside-tolerance", "empty", "threshold", "signed-zero"},
    "surface-certification": {"affine", "plane-clamped", "moved-normal", "wrong-sense", "reversed-sense",
                              "zero-normal", "left-on-knot", "after-knot", "end-knot", "outside",
                              "invalid-uv", "rational", "collapsed"},
    "point-set-summary": {"symmetric", "triangle", "translated", "single", "repeated", "subnormal-distance",
                          "nan", "nonfinite", "centroid-overflow", "order-overflow", "distance-overflow", "empty"},
    "brep-face-normals": {"uv-same", "uv-opposite", "on-face", "near-face", "on-edge", "off-face", "off-trim",
                          "zero-tolerance", "edge-quarter", "edge-reversed", "edge-clamped", "edge-midpoint"},
    "distance-queries": {"pythagorean", "diagonal", "rounded-difference", "tiny", "coincident", "nonfinite",
                         "point-overflow", "vertex", "box-inner", "box-outer", "box-point", "box-nonfinite", "box-overflow"},
    "extrusion-certification": {"line-net", "line", "line-end", "rational-net", "rational", "left-knot", "after-knot"},
    "directional-extent": {"axis", "slanted", "reversed", "scaled", "inside", "zero-direction", "plane-front",
                           "plane-back", "plane-touching", "plane-crossing", "plane-slanted", "plane-reversed", "plane-tiny"},
    "projected-residual": {"hidden-tight", "hidden-too-small", "hidden-clipped", "zero-view", "first-span", "second-span",
                           "insufficient-span-bound", "rational-scaled-view", "rational-scaled-homogeneous", "rational-too-small",
                           "nonpositive-weight", "exact-attained", "upper-jump", "interior-jump", "starts-on-jump", "degree-eight",
                           "degree-nine", "sphere", "sphere-band", "sphere-net", "sphere-band-net", "interval-add", "interval-add-zero",
                           "interval-product", "interval-product-one", "interval-product-zero", "interval-divide", "interval-divide-one",
                           "interval-divide-point", "interval-divide-singular", "interval-subtract-point", "interval-subtract-range",
                           "interval-whole-zero", "interval-overflow"},
    "projected-face-search": {"wall", "wall-net", "sphere", "sphere-net", "sphere-band", "sphere-band-net",
                              "larger-net", "body-forward", "body-reversed", "body-seam"},
    "projected-wire-search": {"line-trim", "line-vertex", "spline", "wire-wins", "isolated-wins",
                              "rational-trim", "circle"},
    "periodic-extent": {"empty-fill", "empty-wrap", "empty-backward", "empty-full", "extend", "extend-wrap",
                        "disjoint", "disjoint-wrap", "outside", "set-point", "set-full", "set-invalid",
                        "complement-empty", "complement-full", "complement-point", "complement-regular",
                        "ordinary", "wrapped", "wrapped-low", "point", "empty"},
    "extent2d": {"union", "intersection", "relations", "scale", "expand-unbounded", "corner", "interior",
                 "outside", "support-line", "map", "diagonal", "outward", "reverse", "miss"},
    "projected-box": {"min-close", "min-far", "max-close", "max-far", "forward", "backward", "one-degree",
                      "oblique", "wide", "excluded", "coincident"},
    "vector3d": {"ordinary", "tiny", "huge", "smaller", "larger", "overflow", "invalid", "first-pivot",
                 "second-pivot", "equal-pivot", "singular", "cross"},
    "surface-silhouette": {"sphere-parallel", "sphere-eye", "sphere-band", "cylinder-parallel", "cylinder-eye",
                           "cone-parallel", "cone-eye"},
    "silhouette-field": {"wall", "wall-eye", "bowl", "hidden-left", "hidden-right"},
    "axis2-placement": {"world-point", "world-vector", "mirror-point", "mirror-vector", "inverse", "alignment",
                        "mirror-matrix", "coaxial"},
    "spline-silhouette-trace": {"bowl-open", "bowl-closed"},
    "spline-silhouette-discovery": {"two-rulings-count", "two-rulings-0", "two-rulings-1", "off-centre-count",
                                   "off-centre-0", "restricted-count", "restricted-0"},
    "polynomial-roots": {"quadratic", "quadratic-repeat", "quadratic-none", "quadratic-linear", "quadratic-zero",
                         "quadratic-roundoff", "cubic-three", "cubic-triple", "cubic-double", "cubic-one", "cubic-fallback",
                         "quartic-four", "quartic-one", "quartic-two", "quartic-square", "quartic-fallback",
                         "quartic-none", "quartic-zero", "quartic-empty-resolvent"},
    "trimmed-face-silhouettes": {"silhouette-count", "silhouette-0", "silhouette-1", "crossing-count",
                                 "crossing-0", "crossing-1", "hole-count"},
    "projected-silhouette-extrema": {"closest", "farthest"},
    "point-neighbor-search": {"point-single-hit", "point-double-hit", "point-alone", "point-limit",
                              "vertex-empty", "vertex-rejected", "vertex-tolerance", "vertex-coincident-first",
                              "vertex-exact-first"},
    "closest-edge-selection": {"empty", "line-trim", "competing-edge", "tied-edges", "rational-interior", "rational-trim"},
    "pseudo-box-geometry": {"skewed-first", "strict-threshold", "distance", "segment", "graze", "miss",
                            "zero-direction", "projection"} | {f"flat-{mask}" for mask in range(8)},
    "face-selection": {"empty", "box-top", "box-top-offset", "box-side", "box-edge", "box-corner",
                       "vertex-narrow", "vertex-wide", "holed-interior", "holed-cutout", "holed-wide-band"},
    "polar-box-transitions": {"empty", "point", "arc", "region", "unbounded", "seeded-collapse", "thin-before",
                             "thin-collapse", "thin-middle", "thin-reopened", "unseeded-collapse", "arc-over-inset",
                             "region-over-inset"},
    "voxel-grid": {"construction", "address-interior", "address-maximum", "address-clamped", "voxel-box", "registration",
                   "ray-start", "ray-first", "ray-last", "ray-ended", "ray-miss", "ray-short", "ray-sorted",
                   "ray-distance-limit", "inside-start", "inside-first", "inside-exit", "outside-element", "stalled-native"},
    "surface-voxel-grid": {"plane-leaf", "trimmed-leaf", "ray-nearest", "ray-reverse", "ray-limit", "ray-miss", "ray-curved"},
    "surface-subdivision-tree": {"single", "odd-grid", "size", "size-min-stop", "aspect", "chord", "turn"},
    "certified-surface-extension": {
        "natural-high", "natural-low", "natural-circle", "ruled-plane-row", "ruled-circle",
        "ruled-different-ratios", "partial-midpoint", "natural-v-low", "below-resolution", "weight-refusal", "weight-retry",
        "tangent-high", "curvature-low", "tangent-circle", "tangent-multiple-mirrors", "curvature-across-knot",
        "ruled-product-high", "ruled-product-piecewise-low",
    },
    "surface-normal-cone": {"plane", "sphere", "cylinder", "cone", "cone-beyond-apex", "torus", "torus-inner",
                            "step", "zero-radius", "center", "axis", "apex-height", "horn", "wide", "invalid",
                            "reach-equator", "reach-mid-latitude", "reach-high-latitude", "reach-narrow-crossing",
                            "reach-near-touch", "reach-zero-tolerance", "reach-planes", "reach-no-hull"},
    "analytic-boundary-extension": {"scaled-plane-high", "scaled-plane-low", "plane-trimmed",
        "cylinder-sweep", "cylinder-height", "cone-slant", "sphere-sweep", "sphere-pole", "torus-sweep", "torus-tube",
        "past-pole", "past-apex", "over-turn", "cylinder-tangent", "offset-high", "offset-low", "offset-height"},
    "surface-side-extensions": {"spline-all", "spline-one", "spline-tiny", "collapsed", "offset",
        "plane-unbounded", "plane-widened", "plane-spline", "cylinder-full", "cylinder-capped", "revolution-open", "retry",
        "cone-capped", "sphere-capped", "sphere-pole-row", "torus-small", "torus-tube-cap", "torus-offset"},
    "ball-side-extensions": {"all-small", "all-caps", "far-small", "tiny", "swapped-caps", "short-shoulder-cap"},
    "spline-chamfer": {"polynomial", "curved-leader", "across", "along"},
    "tangent-chains": {"edges-stadium", "edges-stadium-skip", "edges-stadium-picks", "faces-stadium", "faces-stadium-picks",
        "edges-box", "faces-box", "edges-sheet", "faces-kink-above", "faces-kink-below", "faces-kink-level",
        "edges-boss-140", "edges-boss-145", "edges-boss-250", "edges-overhang"},
    "support-end-rules": {"support-cylinder-ends", "support-cone-ends", "support-extrusion-ends"},
    "face-continuation": {"continuation-invalid", *(f"{case}-{kind}" for case in
        ("bore", "plane", "shifted-plane", "cylinder", "swapped", "cone", "sphere", "torus")
        for kind in ("pairs", "grow", "keep", "picks"))},
    "first-face-hit": {"box-entry", "box-exit", "box-away", "box-edge", "box-corner", "box-on-face",
                       "box-behind-zero", "box-behind", "disk-top", "disk-bottom", "disk-miss",
                       "disk-coplanar", "disk-rim", "bore-through", "bore-wall",
                       "sphere-transverse", "sphere-pole", "sphere-tangent"},
    "face-loop-containment": {f"loops-{case}" for case in (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 12, 19, 20)},
    "face-loop-torus": {"u-band", "u-wrap", "u-reordered", "u-all-forward", "u-all-backward", "u-single-forward",
                        "u-single-backward", "u-many", "v-band", "v-wrap", "v-reordered", "mixed-winding",
                        "seam-boundary", "coincident-seam", "u-swap", "u-conflicting-entries", "u-band-hole",
                        "u-wrap-hole-low", "u-wrap-hole-high", "u-backtracking"},
    "uv-curve-evaluation": {"broken-polynomial", "rational", "singular-weight", "unclamped", "malformed"},
    "face-loop-bands": {"band", "reordered", "reversed", "same-winding", "two-bands", "unpaired", "same-station",
                        "swapped", "band-hole", "lower-pole", "upper-pole", "lower-pole-point", "upper-pole-point",
                        "segmented-rims", "winding-rims"},
    "periodic-surface-parameters": {"ring-zero-weight", "ring-lifts", "torus-lift", "torus-swapped-lift", "cylinder-lift"},
    "analytic-surface-poles": {"plane", "cylinder", "cone", "tiny-cone", "sphere", "small-sphere", "ring", "horn", "spindle",
                               "collapsed-tube", "collapsed-sphere", "refusals"},
    "vertex-fans": {"opposite-octants", "fan-0", "fan-1", "cube"},
    "vertex-fan-blends": {"lower", "upper", "both", "refused", "refused-repeat"},
    "vertex-fan-rounds": {"lower", "upper", "both", "refused", "refused-repeat"},
    "legacy-brep-file": {"shifted-trim", "shifted-end", "lower-ascii", "lower-binary", "old-30-ascii", "old-31-binary",
                         "old-32-big", "old-offset-30-ascii", "old-offset-32-binary", "old-curved-offset", "old-composite"}
                         | {f"{shape}-{encoding}" for shape in ("box", "sheet", "cylinder", "cavity")
                                             for encoding in ("ascii", "binary")},
    "legacy-brep-file-header": {"current-ascii", "current-little", "current-big", "headerless", "leading-lf",
                                "before-healer", "crlf-signed", "binary-healer-tag", "short-binary-version",
                                "short-binary-healer", "invalid-ascii-version", "missing-ascii-healer"},
    "surface-approximation": {"bilinear-controls", "bilinear", "exact-copy", "wave", "wave-refused", "quarter"},
    "surface-boundary-splits": {"plane-u", "plane-v", "rational-u", "rational-v", "flat", "length-plane", "length-refused",
                                "saddle-off", "saddle-u", "saddle-v", "bulge-interior", "bulge-length", "rational-angle"},
    "blend-join-gap": {"convex-near", "convex-in", "convex-out", "curved-in", "concave-near", "concave-out", "unequal-down",
                       "unequal-reach", "tilted", "wrong-ring", "straight-gap", "bent-gap", "unequal-gap", "short-arc",
                       "folded-rail", "sagitta", "rail-curvature", "section-convex-near", "section-convex", "section-concave",
                       "section-chamfer", "section-curved", "trace-factor", "trace-both", "trace-no-surface",
                       "trace-across-v", "trace-quarter", "trace-turnback", "trace-closed"} |
                      {f"section-{corner}-{rail}-{side}"
                       for corner in ("convex-near", "convex", "concave", "chamfer")
                       for rail in ("first", "second") for side in ("wall", "cap")},
    "blend-rail-splits": {"straight", "curved", "before-gap", "whole", "deviating", "duplicate", "reverse-line"},
    "blend-rail-reconnect": {"start-line", "end-line", "start-rational", "end-rational", "no-snap", "end-polyline", "end-corner"},
    "rollover-support-edge": {"line", "reverse", "first-of-two", "swapped-first-of-two", "two-branches", "overlap", "curved",
                              "contact-at-anchor", "missing-cut", "off-start", "coincident"},
    "cliff-rollover-rail": {"forward", "reverse", "curved", "missing-crossing"},
    "cliff-rollover-side": {"reuse", "extend", "forward", "reverse", "two-crossings", "existing-split",
                            "projected-opposite", "missing-contact"},
    "extended-cliff-rollover": {"open-forward", "open-reverse", "closed-plane", "closed-reverse", "closed-quadratic", "short-extension"},
    "trimmed-cliff-rollover": {"plane", "reverse", "quadratic", "above-corners"},
    "blend-rollover-steps": {"leaving", "same-edge", "skip-crash", "unprocessed-start", "unprocessed-end", "corner", "corner-follow", "tangent"},
    "blend-rail-crossings": {"box-top-start", "box-top-end", "box-wall-start", "box-outside", "cylinder-seam"},
    "segmented-rollover-edits": {"corner-low", "corner-high", "corner-missing", "divide-low", "divide-high"},
    "segmented-cliff-insertion": {"plane", "quadratic", "outside"},
    "tangent-rollover-retrace": {"forward", "opposed-normal", "backward", "curved-support"},
    "tangent-rollover-insertion": {"forward", "backward"},
    "whole-tangent-rollover": {
        "narrow", "opposed", "wide", "same-width", "short-edge", "diagonal", "both-planar",
        "plane-cylinder-roll", "plane-cylinder-on", "plane-cylinder-no-center",
        "cylinders-roll", "cylinders-on", "cylinders-no-center",
        "dual-solid-one", "dual-solid-two",
        "concave-step-near", "concave-step-medium", "concave-step-equal-radii", "concave-step-wide", "concave-step-small-rim",
        "sampled-skew", "sampled-opposed", "sampled-partial", "sampled-curved-guide",
        "clearance-interior", "clearance-cap-touch",
        "batch-apart", "batch-beside-clear", "batch-beside-overlap", "batch-sampled-cap-contact",
        "chain-two", "chain-three-reversed", "chain-and-apart", "chain-rolled-strip",
        "chain-support-seam", "chain-opposed-support-chart", "chain-both-support-seams", "chain-skew-support-seam",
        "chain-cylinder-run-on", "chain-cylinder-explicit", "chain-cylinder-unequal", "chain-cylinder-away", "chain-cylinder-shifted-gap",
        "chain-cylinder-retained-joint",
        "chain-cylinder-seam-after-round", "chain-cylinder-turn-round-restore",
        "chain-cylinder-pocket-wrap", "chain-cylinder-pocket-stay", "chain-cylinder-pocket-crossing", "chain-cylinder-pockets-crossing",
        "chain-cylinder-pocket-first-side", "chain-cylinder-pocket-last-side",
        "cylinder-opening-round", "cylinder-opening-round-large",
        "cylinder-opening-round-across-seam", "cylinder-opening-round-across-seam-both",
        "fin-at-seam-union", "fin-at-seam-roots", "fin-at-seam-top",
        "fin-across-seam-union", "fin-across-seam-roots", "fin-across-seam-top",
        "fin-away-from-seam-union", "fin-away-from-seam-roots", "fin-away-from-seam-top",
        "fin-at-seam-moved", "fin-at-seam-restored", "fin-across-seam-moved", "fin-across-seam-restored",
        "fin-away-from-seam-moved", "fin-away-from-seam-restored",
        "fin-at-seam-cliffs", "fin-across-seam-cliffs", "fin-away-from-seam-cliffs",
        "fin-at-seam-half-top", "fin-at-seam-short-top", "fin-across-seam-short-top",
        "fin-at-seam-half-cliffs", "fin-at-seam-short-cliffs", "fin-across-seam-short-cliffs",
        "fin-at-seam-half-joints", "fin-at-seam-short-joints", "fin-across-seam-short-joints",
    },
    "hermite-span-accuracy": {"all-samples", "second-fails", "first-fails", "dropped", "minimum-width"},
    "surface-knot-traces": {"drop-one-span", "drop-two-spans", "lift-roof", "lift-roof-treeless"},
    "surface-drop-boundary-moves": {
        f"{case}-{side}" for case in ("isoline", "shallow", "tight", "outside", "refused", "negative")
        for side in range(4)
    } | {"fold-net", "fold-offset", "fold-offset-local"},
    "selected-curve-and-pipe-sweeps": {
        "box-default", "box-capped", "two-faces", "two-edge-owners", "trimmed-wires", "empty",
        "pipe-ellipse-0", "pipe-ellipse-1", "pipe-ellipse-2", "pipe-ellipse-3", "pipe-ellipse-4",
        "pipe-circle-0", "pipe-circle-1", "pipe-knot-left",
    },
    "planar-miter-limits": {
        *(f"turn-{angle}" for angle in ("0.5", "1", "1.2", "2.5", "10", "30", "41", "42")),
        "turn-shifted", "closed-thin", "closed-valid", "small-refused", "small-valid",
        "shallow-0.001", "shallow-0.1", "shallow-1", "shallow-3", "arc-line", "line-arc",
        "extend-open", "extend-closed", "extend-periodic", "extend-curved",
    },
    "planar-boolean-strips": {
        "strip", "exit", "touch", "bowed", "grown", "reversed", "translated", "parallel",
        "band-line", "band-bowed", "band-short", "band-far-end",
    },
    "curved-boolean-strips": {"plane-strip", "cylinder-strip", "cone-strip", "junction", "end-at", "side-event", "slab-gap"},
    "legacy-procedural-blends": {"archived-blend-ascii", "archived-blend-little", "archived-blend-big", "archived-body",
                                  "archived-kept", "archived-cylinder-pair", "archived-plate-boundary", "archived-blend-rail",
                                  "coincident-cylinder-partial", "coincident-cylinder-seam", "overlapping-cylinder-sectors",
                                  "swapped-cylinder-sectors"},
    "singular-surface-splits": {"single-crossing", "two-crossings", "near-tangent", "rational",
                                "parallel-throughout", "no-rise", "near-end-tolerance", "tangent-ignored"},
    "sphere-trace-spans": {"interior", "knot-crossing", "near-pole", "falling", "seam-clamp", "pole-clamp", "pole-end",
                           "off-image", "zero-tolerance", "zigzag", "nonmonotone-polygon", "unchanged-chain", "zigzag-chain",
                           "turn-at-joint", "collapsed-handle", "off-refit", "bad-shape"},
    "spline-tangent-contacts": {"saddle", "opposite-normal", "translated", "near-miss", "parallel-miss", "tangent-line",
                                "transverse", "crossing-junction", "separated-branches", "step-tangent", "step-clipped",
                                "step-out", "step-two-held", "step-held-and-clipped", "step-crossing", "step-unresolved",
                                "step-close-tangent", "probe-tangent-line", "probe-tangent-saddle", "probe-crossing-saddle",
                                "probe-parallel-miss", "probe-transverse", "probe-translated", "probe-coincident-corner",
                                "probe-singular", "march-line", "march-ring", "march-known-junction", "march-discovered-junction",
                                "fitted-tangent-line", "fitted-clipped-line", "fitted-tangent-ring", "fitted-saddle", "fitted-near-miss",
                                "retain-tangent", "replace-tangent", "retain-crossing", "replace-crossing", "retain-in-tangent-band",
                                "secondary-saddle", "corner-alias-second", "corner-alias-first", "separate-corner", "edge-interior-alias",
                                "partial-coincidence-interior", "partial-coincidence-remote-tangent", "self-same-domain",
                                "self-overlapping-domains", "self-touching-domains", "self-disjoint-domains",
                                "self-distinct-supports", "self-disjoint-tangent", "self-folded-ribbon",
                                "self-closed-ribbon", "self-crossing-on-seam", "self-varying-rulings", "self-retrace-line",
                                "self-retrace-projective", "self-retrace-axial-contact", "self-retrace-axial-gap",
                                "self-retrace-sheared", "self-retrace-sheared-reversed", "boundary-entry-exit",
                                "boundary-entry-owner-disabled", "boundary-two-shared-corners", "boundary-isolated-corner", "boundary-shared-edge",
                                "boundary-tangent-edge-exit", "boundary-tangent-edge-entry", "boundary-short-edge",
                                "deferred-nothing-traced", "deferred-crossing-along", "deferred-near-tangent-reversed",
                                "deferred-tangent-retained", "deferred-curved-excursion", "deferred-curved-along",
                                "deferred-past-edge-end", "deferred-gap-refused", "boundary-folded-starts",
                                "boundary-cluster-prefers-tangent", "boundary-cluster-prefers-smaller-gap",
                                "boundary-cluster-keeps-earlier", "boundary-cluster-skips-other-side",
                                "boundary-cluster-keeps-crossing", "boundary-cluster-skips-distant", "boundary-cluster-checks-between",
                                "end-cluster-both-ends", "end-cluster-untraced", "end-cluster-one-witness", "end-cluster-separated"},
    "surface-from-parameters": {
        "plane", "plane-through", "plane-skew", "cylinder", "cylinder-turn", "cylinder-too-wide",
        "cone-apex", "cone-past-apex", "cone-negative-origin", "cone-shrinking",
        "sphere", "sphere-past-pole", "torus", "torus-shifted-phase", "torus-spindle", "torus-wide-tube",
        "spline", "spline-outside", "rational", "rational-signed", "frame-skew", "reversed", "ball-patch",
    },
    "wrapped-geometry-validation": {
        "volume-bend", "volume-bend-zone", "volume-unbend-zone", "volume-bad-neutral",
        "volume-twist-negative", "volume-short-twist", "volume-chain",
        "embedded-valid", "embedded-bad-volume", "embedded-point", "embedded-both", "embedded-borrowed",
        "offset-plane", "offset-cylinder", "offset-collapsed-cylinder",
        "offset-depth", "mixed-depth", "trim-depth", "volume-depth",
    },
    "continuation-length": {
        "short-u", "short-v", "rational-u", "nonlinear-u", "arc-short", "arc-long",
        "arc-diameter", "arc-ambiguous", "arc-radius-unresolved",
    },
    "surface-fold-certificate": {
        "plane", "invalid-domain", "sphere-rim", "sphere-past-pole", "cylinder-turn",
        "cone-short", "cone-apex", "cone-past-apex", "torus-full-tube", "spindle-fold",
        "bilinear-short", "bilinear-fold", "cubic-edge", "collapsed-edge", "c0-fold", "c0-crease",
        "rational-cylinder", "rational-weight", "ulp-cut", "overflow", "extrusion-short", "extrusion-fold",
        "revolution-rim", "revolution-apex", "between-samples", "new-collapsed-edge",
    },
    "coincident-line-gap": {"shallow", "medium", "deep", "grazing-union", "grazing-union-swapped", "medium-union", "medium-union-swapped",
                            "deep-union", "deep-union-swapped"},
    "edge-wire-copies": {"wires", "append", "empty-selection"},
    "topology-copy-and-closure": {
        "points", "append", "empty-selection", "closed-box", "open-box", "disk", "cylinder",
        "edge-touching-boxes", "sound-box", "sound-reversed", "sound-open", "sound-cylinder",
    },
    "closed-region-split": {
        "inside-box", "outside-box", "keep-exterior", "inside-cylinder",
        "redistribute-from-inside", "redistribute-from-outside", "lamina-refusal", "already-separated", "attached-wires",
    },
    "spine-region-split": {
        "spine-distinct", "spine-paired", "spine-separated", "spine-searched", "nonspine",
        "exterior-sheet", "exterior-box", "exterior-reversed", "exterior-cylinder",
    },
    "automatic-region-assignment": {"open-pocket", "closed-pocket"},
    "imprint-end-continuation": {
        "cubic-start", "cubic-end", "rational-start", "rational-end", "diagonal", "analytic-diagonal",
        "pole-start", "pole-start-first", "pole-start-second", "pole-end", "pole-end-first", "pole-end-second",
        "circle-outside-input", "circle-outside-angles",
        "endpoint-face", "endpoint-tie", "endpoint-last", "endpoint-edge", "endpoint-missing",
        "cylinder-circle-discovery", "cylinder-ellipse-discovery",
        *{name + suffix for name in ("circle-start", "circle-end", "circle-reversed-start", "circle-reversed-end", "ellipse-end")
          for suffix in ("", "-input", "-angles")},
    },
    "trim-curve-loops": {
        "ordinary-junction", "reversed-junction", "wrapped-junction", "different-loops", "nonadjacent",
        "two-use-junction", "append-insert", "uv-corner-touch", "uv-corner-cross", "uv-interior",
        "uv-loop-wrap", "uv-near-start", "spatial-touch", "spatial-off-surface", "split-middle", "cut-geometry",
        "contact-linear", "contact-zero-tangent", "crease-control-hull",
    },
    "open-plane-cut": {
        "mid", "oblique", "outside-retain", "outside-remove", "coplanar", "reversed", "cylinder", "sheet", "zero-normal",
        "loose-cube-cut", "loose-cube-miss", "mixed-cut", "mixed-no-faces", "short-normal",
        "wire-cross", "wire-cross-reversed", "wire-negative", "wire-positive", "wire-touch", "wire-coplanar", "wire-circle", "wire-rational",
    },
    "independent-geometry-transforms": {
        "rational-curve", "signed-line", "curve-refusals", "ellipse", "rational-surface", "surface-refusals",
        "plane", "sphere", "cylinder", "cone",
    },
    "mirror-and-surface-projection": {
        "box-counts", "box-vertices", "box-edges", "cylinder-counts", "cylinder-vertices", "cylinder-edges",
        "projection-line", "projection-clipped", "projection-miss", "projection-rational", "projection-ruled",
    },
    "coincident-line-preclassification": {
        "parallel", "crossing-reversed", "indeterminate-ends", "one-end-outside", "at-limit", "rotated-box",
        "wr619-cap-bottom", "wr619-cap-top", "wr619-union", "wr619-vertical", "wr619-vertical-outer", "wr619-union-swapped",
        "wr619-ordinary", "wr619-zero-zones",
    } | {f"wr619-{shape}-{remote}" for shape in ("pocket", "notch") for remote in ("none", "first", "second")},
    "rounded-slab-union": {f"{case}{suffix}" for case in ("near", "middle", "upper", "away") for suffix in ("", "-swapped")},
    "coincident-surface-cover": {
        "bilinear-safe", "bilinear-fold", "polynomial-adjacent", "polynomial-contained",
        "polynomial-separated", "rational-cylinder",
        "wrapped-cylinder", "cylinder-at-seam", "cylinder-contained-arc", "wrapped-torus",
        "cylinder-rounded-crossing-endpoint", "cylinder-rounded-single-copy",
        "projective-adjacent", "projective-separated", "projective-wrapped-cylinder",
        "affine-rounded-adjacent", "projective-rounded-adjacent", "projective-rounded-cylinder",
        "projective-sheet-sewn", "projective-sheet-merged", "projective-sheet-retained",
        "torus-sewn", "torus-merged", "torus-retained",
        "torus-sewn-hole", "torus-merged-hole", "torus-retained-hole",
    },
    "revolution-inversion": {"positive", "negative", "negative-seam", "high-seam", "near-seam", "pole",
                             "window-copy", "off-meridian", "outside-sweep", "off-profile",
                             "unbounded-above", "unbounded-below", "unbounded-spline-sweep", "unbounded-off-spline", "unbounded-negative-side",
                             "unbounded-near-upper", "unbounded-cylinder", "unbounded-far-cone", "unbounded-torus",
                             "unbounded-sphere-pole"},
    "fin-seam-transition": {
        f"{case}-retry" for case in ("seam-90", "seam-92", "seam-925", "seam-928", "seam-93", "seam-94", "seam-95", "seam-955", "across-93", "away-93")
    } | {f"{case}-top" for case in ("seam-90", "seam-92", "seam-925", "seam-95", "across-93", "away-93")}
      | {"seam-93-rejected-edge", "seam-94-rejected-edge"},
    "blend-rollover-classification": {"inside", "along-edge", "grazing", "edge-to-face", "short-start", "short-end",
                                      "segmented", "whole-first", "whole-second", "whole-right", "closed-loop", "unclosed"},
    "point-picks": {
        "edges-repeat", "edges-ambiguous", "edges-miss", "edge-exact-reach", "edge-tight-pair", "edges-empty",
        "vertices-corners", "vertices-ambiguous", "vertices-miss", "vertex-tight-pair",
        "face-interior", "face-within", "face-outside", "face-just-outside", "face-on-edge", "face-on-vertex", "face-in-solid",
        "custom-edge-ambiguity", "custom-edge-one-reached", "custom-vertex-ambiguity", "custom-vertex-outside-ambiguity",
        "cylinder-rim", "cylinder-face", "cylinder-rim-face", "cylinder-cap", "invalid-picks"},
    "edge-turns": {
        "joint-straight", "joint-square", "joint-reverse", "joint-shallow", "joint-zero", "joint-small", "joint-nan",
        "corner-square", "corner-reverse", "corner-tangent", "corner-wall", "direction-closed",
        "convex-smooth", "convex-inner", "convex-outer", "convex-kink-below", "convex-kink-above", "convex-closed",
        "convex-kink-near-below", "convex-kink-near-above", "convex-sector-rim",
        "jet-knot-start", "jet-knot-end", "jet-stationary", "jet-knot-start-direction", "jet-knot-end-direction",
        "jet-stationary-direction", "jet-knot-start-convexity", "jet-knot-end-convexity", "jet-stationary-convexity",
        "tangent-box", "tangent-box-wide", "tangent-kink-below", "tangent-kink-above", "tangent-kink-limit",
        "tangent-cylinder-seam", "tangent-cylinder-rim", "tangent-sector-rim",
        "chart-before-knot", "chart-after-knot", "chart-clamp-small", "chart-clamp-large", "chart-convex-small", "chart-convex-large",
        "chart-period-shift",
        "g2-cylinder", "g2-torus", "g2-box", "g2-round-top", "g2-round-front", "g2-round-loose",
        "definition-planar", "definition-bump", "definition-c0", "definition-c1", "definition-c2",
        "definition-c0-pair", "definition-c0-three-cells",
        "procedural-end-first", "procedural-end-second", "procedural-skew-ids",
        "procedural-skew-g1-first", "procedural-skew-g1-second",
        "procedural-skew-g2-first", "procedural-skew-g2-second",
        "procedural-frame-first-forward", "procedural-frame-first-reverse",
        "procedural-frame-second-forward", "procedural-frame-second-reverse",
        "procedural-step-first-forward", "procedural-step-first-reverse",
        "procedural-step-second-forward", "procedural-step-second-reverse",
        "procedural-sector-first", "procedural-sector-second",
        "definition-round-g1", "definition-round-g2",
        "jet-knot-start-tangency", "jet-stationary-tangency"},
    "geometric-queries": {
        "surface-cv-open", "surface-cv-double-seam", "surface-cv-seam-pole", "surface-cv-unclamped",
        "surface-cv-near-seam", "surface-cv-outside-seam", "surface-cv-point-falloff", "surface-cv-row-falloff",
        "surface-cv-column-falloff", "surface-cv-hard-falloff", "surface-cv-open-absolute", "surface-cv-open-displaced",
        "surface-cv-sphere-knots", "surface-cv-sphere-original", "surface-cv-sphere-absolute", "surface-cv-sphere-displaced",
        "surface-cv-invalid",
        "surface-cv-open-absolute-boundary", "surface-cv-open-displaced-boundary",
        "surface-cv-sphere-absolute-boundary", "surface-cv-sphere-displaced-boundary",
        "editable-control-cylinder", "editable-control-cone", "editable-control-torus",
        "editable-control-quad", "editable-control-triangle", "editable-control-refusals",
        "surface-deviation-certificate", "surface-rebuild-bounds", "surface-rebuild-own", "surface-rebuild-coarse",
        "surface-rebuild-refusals",
        "control-seam-same", "control-seam-reversed", "control-seam-closed-weights", "control-seam-unclamped",
        "control-seam-degree", "control-seam-count", "control-seam-knots", "control-seam-weights", "control-seam-points",
        "control-seam-body", "control-seam-absolute-lower", "control-seam-absolute-upper", "control-seam-soft-lower",
        "control-seam-soft-upper", "control-seam-interior-lower", "control-seam-interior-upper", "control-seam-body-mismatch",
        "face-control-plane-cylinder-net", "face-control-plane-cylinder-body", "face-control-plane-cylinder-refusal",
        "face-control-plane-cone-net", "face-control-plane-cone-body", "face-control-plane-cone-refusal",
        "face-control-plane-box-body", "face-control-plane-box-edge",
        "mirror-match-position-measure", "mirror-match-position-net", "mirror-match-tangent-measure",
        "mirror-match-tangent-net", "mirror-match-curvature-measure", "mirror-match-curvature-net",
        "mirror-match-reversed-maximum-v-measure", "mirror-match-reversed-maximum-v-net",
        "mirror-match-sheet", "mirror-match-refusals",
        "boundary-match-position-one-measure", "boundary-match-position-one-net",
        "boundary-match-position-three-measure", "boundary-match-position-three-net",
        "boundary-match-tangent-measure", "boundary-match-tangent-net", "boundary-match-curvature-measure", "boundary-match-curvature-net",
        "boundary-match-reversed-refinement-measure", "boundary-match-reversed-refinement-net", "boundary-match-crease-measure",
        "boundary-match-crease-net", "boundary-match-sheet", "boundary-match-refusals",
        "sheet-grid-crease-net", "sheet-grid-crease-boxes", "sheet-grid-crease-topology",
        "sheet-grid-flat-net", "sheet-grid-flat-boxes", "sheet-grid-flat-topology",
        "sheet-grid-sphere-joined", "sheet-grid-sphere-topology", "sheet-grid-torus-joined", "sheet-grid-torus-topology",
        "sheet-grid-refusals",
        "free-curve-arc-0.1", "free-curve-arc-0.01", "free-curve-arc-0.001", "free-curve-arc-angle",
        "free-curve-line", "free-curve-near-closed", "free-curve-circle", "free-curve-invalid",
        "free-curve-periodic-2-chord", "free-curve-periodic-2-angle", "free-curve-periodic-3-chord", "free-curve-periodic-3-angle",
        "free-curve-periodic-5-chord", "free-curve-periodic-5-angle", "brep-outer-shells", "brep-outer-shell-record",
        "sheet-turn-rectangle", "sheet-turn-single-and-shell", "sheet-turn-record", "sheet-turn-refusals",
        "mesh-tolerance-presets", "mesh-tolerance-keys", "mesh-tolerance-size-floor", "mesh-tolerance-invalid", "mesh-tolerance-angle-floor",
        *(f"curve-tight-box-{case}" for case in ("polynomial", "rational", "clipped", "point", "hermite")),
        *(f"curve-tight-box-extension{case}" for case in ("", "-only", "-left", "-circle", "-rational", "-before-pole", "-pole", "-hermite")),
        *(f"spline-volume-{case}-bounds" for case in ("tilted", "flat-u")),
        *(f"spline-volume-knots-{axis}" for axis in ("u", "v", "w")),
        *(f"spline-volume-guess-{case}" for case in ("origin", "interior", "far", "tie")),
        *(f"spline-volume-partition-{case}" for case in ("interior", "boundary", "outside")),
        *(f"analytic-volume-cut-{case}" for case in ("forward", "reverse")),
        "spline-volume-status",
        *(f"volume-map-{case}-{shape}" for case in ("twist", "twist-left", "twist-axis", "bend", "bend-seam", "unbend", "unbend-left")
          for shape in ("jet", "world", "inverse", "domain")),
        "volume-map-boundary", "volume-map-bend-axis-inverse",
        "volume-chain-parameters", "volume-chain-model", "volume-chain-inverse", "volume-chain-seam",
        "volume-domain-segments", "volume-domain-points", "volume-domain-chain",
        *(f"volume-inverse-{case}" for case in ("bend-seam", "bend-preferred", "twist", "affine", "chain",
            "chain-model", "unbend-outside")),
        *(f"volume-curve-{case}" for case in ("parameters", "model", "end")),
        *(f"volume-surface-{case}" for case in ("parameters", "model", "clamped")),
        *(f"volume-box-{case}" for case in ("twist-short", "twist-negative", "twist-full", "twist-world",
          "bend-short", "bend-wide", "bend-outside", "bend-radial-ray",
          "unbend-regular", "unbend-cut", "unbend-origin", "chain-nodes")),
        *(f"bend-trim-{case}" for case in ("inside", "shifted", "lower-shifted", "seam", "whole", "null-radius")),
        "affine-volume-jet",
        *(f"exact-volume-curve-{case}" for case in ("affine", "twist", "tilted", "bend", "unbend", "chain", "nonlinear")),
        *(f"exact-volume-surface-{case}" for case in ("affine", "twist", "tilted", "bend", "unbend")),
        *(f"analytic-volume-{case}" for case in ("bend-arc", "bend-reverse", "bend-zero", "unbend-line", "unbend-cut",
          "bend-cylinder", "bend-cylinder-shift", "unbend-plane")),
        *(f"mesh-face-edges-{face}" for face in range(4)),
        *(f"mesh-triangle-{case}" for case in ("valid", "repeated", "invalid")),
        "mesh-cylinder-face-counts", "mesh-cylinder-edge-counts",
        "brep-enclosing-displaced", "brep-enclosing-rotation", "brep-shell-box-loose", "brep-shell-box-tight", "brep-shell-box-point", "brep-shell-box-wire",
        "brep-operand-tolerance-short-edge", "brep-operand-tolerance-fine-zone", "brep-operand-tolerance-below-floor",
        "brep-operand-tolerance-relative-floor", "brep-operand-tolerance-invalid-trial",
        "body-face-sections-corner", "body-face-sections-double-loop", "body-face-sections-disjoint",
        "body-face-imprint-corner", "body-face-imprint-double-loop", "body-face-imprint-disjoint",
        "boolean-face-selection-corner", "boolean-face-selection-double-loop", "boolean-face-selection-disjoint", "boolean-face-selection-nested",
        "boolean-postfix-forest", "boolean-reverse-fold", "boolean-planar-sheet-lists", "boolean-planar-sheet-rejects-separated-planes",
        "boolean-planar-merge-partitions",
        "split-faces-plane", "split-faces-two-planes", "split-faces-cylinder", "split-faces-miss", "split-faces-single",
        "split-body-plane", "split-body-miss", "split-body-nick", "split-body-sheet", "split-body-reversed-sheet",
        "split-body-annulus", "split-body-tangent", "split-body-holed-sheet",
        "brep-planar-section-mid", "brep-planar-section-coplanar", "brep-planar-section-edge", "brep-planar-section-miss",
        "brep-planar-section-annulus",
        "brep-boundary-crossing", "brep-boundary-shared-face", "brep-boundary-shared-edge", "brep-boundary-shared-vertex",
        "brep-boundary-disjoint", "brep-boundary-self", "brep-curve-through", "brep-curve-edge", "brep-curve-overlap", "brep-curve-disjoint",
        "brep-boundary-curved",
        "directed-projection-through", "directed-projection-reversed", "directed-projection-limited", "directed-projection-short",
        "directed-projection-oblique", "directed-projection-hole", "directed-projection-cylinder",
        "trim-face-square", "trim-face-across", "trim-face-cross", "trim-face-circle", "trim-face-slit", "trim-face-away",
        "trim-face-dangling", "trim-remove-inner", "trim-remove-outer", "trim-remove-box", "trim-remove-invalid",
        "trim-open-cubic", "trim-open-cubic-branch-first", "trim-open-disk", "trim-open-saddle", "trim-open-saddle-keep", "trim-remove-radial",
        "trim-open-chain", "trim-open-chain-with-branch", "trim-open-loop-pair", "trim-open-chain-dangling",
        "trim-open-interior-crossings", "trim-open-self-cross",
        "trim-open-interior-crossings-reversed", "trim-open-overlap", "trim-open-overlap-slit",
        "trim-periodic-ring", "trim-periodic-ring-shifted", "trim-periodic-ring-reversed", "trim-periodic-rings",
        "trim-periodic-seam", "trim-periodic-generator",
        "trim-periodic-arc-ring", "trim-periodic-arc-slit", "trim-periodic-frustum",
        "surface-place-seam-cylinder-half", "surface-place-seam-cylinder-placed", "surface-place-seam-cylinder-band",
        "surface-place-seam-cylinder-through", "surface-place-seam-cylinder-oblique", "surface-place-seam-cylinder-spline",
        "surface-place-seam-cone-apex", "surface-place-seam-sphere-cap", "surface-place-seam-sphere-through",
        "surface-place-seam-sphere-untrimmed", "surface-place-seam-sphere-lune", "surface-place-seam-torus-half",
        "surface-place-seam-torus-tube-gap", "surface-place-seam-torus-tube-through", "surface-place-seam-revolution-line",
        "surface-place-seam-revolution-arc", "surface-place-seam-revolution-unbounded",
        "surface-place-seam-refusals",
        "surface-place-seam-cylinder-narrow", "surface-place-seam-torus-narrow", "surface-place-seam-torus-narrow-split",
        "surface-seam-model-cylinder-narrow", "surface-seam-model-torus-narrow",
        "boolean-result-topology-corner", "boolean-result-topology-double-loop", "boolean-result-topology-disjoint", "boolean-result-topology-nested",
        "boolean-face-selection-coincident-copy", "boolean-result-topology-coincident-copy",
        "boolean-face-selection-coincident-interface", "boolean-result-topology-coincident-interface",
        "boolean-face-selection-coincident-sheared-interface", "boolean-result-topology-coincident-sheared-interface",
        "boolean-face-selection-coincident-partial-interface", "boolean-result-topology-coincident-partial-interface",
        "boolean-face-selection-coincident-inset-interface", "boolean-result-topology-coincident-inset-interface",
        "boolean-face-selection-coincident-mixed-crossing", "boolean-result-topology-coincident-mixed-crossing",
        "boolean-face-selection-coincident-mixed-recess", "boolean-result-topology-coincident-mixed-recess",
        "boolean-face-selection-coincident-mixed-opposed", "boolean-result-topology-coincident-mixed-opposed",
        "boolean-face-selection-cylinder-frustum-rim", "boolean-result-topology-cylinder-frustum-rim",
        "boolean-face-selection-joined-frusta-rim", "boolean-result-topology-joined-frusta-rim",
        "boolean-face-selection-coincident-cylinder", "boolean-result-topology-coincident-cylinder",
        "boolean-face-selection-coincident-annulus", "boolean-result-topology-coincident-annulus",
        "boolean-face-selection-continued-cylinder", "boolean-result-topology-continued-cylinder",
        "boolean-face-selection-continued-cone", "boolean-result-topology-continued-cone",
        "boolean-face-selection-continued-annulus", "boolean-result-topology-continued-annulus",
        "boolean-face-selection-shifted-cylinder", "boolean-result-topology-shifted-cylinder",
        "boolean-face-selection-shifted-frustum", "boolean-result-topology-shifted-frustum",
        "boolean-face-selection-shifted-annulus", "boolean-result-topology-shifted-annulus",
        "turn-periodic-band-seam-eighth-turn", "turn-periodic-band-seam-quarter-turn",
        "boolean-face-selection-axial-overlap-cylinder", "boolean-result-topology-axial-overlap-cylinder",
        "boolean-face-selection-axial-contained-cylinder", "boolean-result-topology-axial-contained-cylinder",
        "boolean-face-selection-axial-overlap-cone", "boolean-result-topology-axial-overlap-cone",
        "boolean-face-selection-axial-overlap-annulus", "boolean-result-topology-axial-overlap-annulus",
        "boolean-face-selection-axial-shifted-cylinder", "boolean-result-topology-axial-shifted-cylinder", "boolean-result-vertices-axial-shifted-cylinder",
        "boolean-face-selection-axial-shifted-contained", "boolean-result-topology-axial-shifted-contained", "boolean-result-vertices-axial-shifted-contained",
        "boolean-face-selection-axial-shifted-cone", "boolean-result-topology-axial-shifted-cone", "boolean-result-vertices-axial-shifted-cone",
        "boolean-face-selection-axial-shifted-annulus", "boolean-result-topology-axial-shifted-annulus", "boolean-result-vertices-axial-shifted-annulus",
        "boolean-face-selection-axial-shifted-swapped-cylinder", "boolean-result-topology-axial-shifted-swapped-cylinder", "boolean-result-vertices-axial-shifted-swapped-cylinder",
        "boolean-face-selection-axial-shifted-equal-cylinder", "boolean-result-topology-axial-shifted-equal-cylinder", "boolean-result-vertices-axial-shifted-equal-cylinder",
        "boolean-face-selection-axial-shifted-equal-annulus", "boolean-result-topology-axial-shifted-equal-annulus", "boolean-result-vertices-axial-shifted-equal-annulus",
        "boolean-face-selection-axial-shifted-flush-cylinder", "boolean-result-topology-axial-shifted-flush-cylinder", "boolean-result-vertices-axial-shifted-flush-cylinder",
        "boolean-face-selection-axial-radial-step", "boolean-result-topology-axial-radial-step", "boolean-result-vertices-axial-radial-step",
        "boolean-face-selection-axial-radial-cavity", "boolean-result-topology-axial-radial-cavity", "boolean-result-vertices-axial-radial-cavity",
        "boolean-face-selection-axial-radial-annuli", "boolean-result-topology-axial-radial-annuli", "boolean-result-vertices-axial-radial-annuli",
        "boolean-face-selection-axial-radial-frusta", "boolean-result-topology-axial-radial-frusta", "boolean-result-vertices-axial-radial-frusta",
        "boolean-face-selection-axial-radial-touch", "boolean-result-topology-axial-radial-touch", "boolean-result-vertices-axial-radial-touch",
        "boolean-face-selection-axial-radial-separated", "boolean-result-topology-axial-radial-separated", "boolean-result-vertices-axial-radial-separated",
        "polygon-topology-paired", "polygon-topology-radial", "polygon-topology-holed-prism",
        "polygon-face-normal-triangle", "polygon-face-normal-warped", "polygon-face-normal-crossed",
        "polygon-face-normal-collinear", "polygon-face-normal-holed",
        "polygon-transform-prism", "polygon-transform-rigid", "polygon-transform-reflect",
        "polygon-transform-rotated-scale", "polygon-transform-flatten", "polygon-transform-collapse",
        "polygon-vertex-bound", "polygon-bound-single", "polygon-bound-initial", "polygon-bound-removed",
        "polygon-bound-transformed", "polygon-composite-initial", "polygon-composite-removed", "polygon-composite-empty",
        "polygon-loop-interior", "polygon-loop-hole", "polygon-loop-rim", "polygon-loop-projection",
        "polygon-loop-offset", "polygon-loop-outside", "polygon-loop-strut", "polygon-loop-collinear",
        "polygon-edge-spatial", "polygon-segment-witnesses",
        "polygon-uv-edge-plane", "polygon-uv-edge-sphere", "polygon-uv-edge-spline", "polygon-composite-delete",
        "polygon-deviation-below", "polygon-deviation-within", "polygon-deviation-above", "polygon-deviation-transform",
        "polygon-corners-original", "polygon-corners-reflect", "polygon-corners-flatten", "polygon-corners-collapse", "polygon-corners-rotate",
        "point-box-horizontal", "point-box-elevated", "point-box-oblique", "point-box-fitted", "point-box-far", "point-box-line",
        "point-box-line-constrained", "point-box-scattered", "point-box-point", "point-box-empty", "point-box-centroid-50",
        "point-box-centroid-100", "point-box-centroid-103", "point-box-centroid-150", "polygon-body-vertex-bounds", "polygon-body-point-bounds",
        "point-sequence-square", "point-sequence-open", "point-sequence-negative", "point-sequence-reversed", "point-sequence-closed-repeat",
        "point-sequence-twice", "point-sequence-crossed", "point-sequence-tilted", "point-sequence-empty", "point-sequence-point", "point-sequence-line",
        "triangle-decomposition", "triangle-area-squared",
        "certified-verdicts", "certified-distance", "certified-vector-operations",
        "certified-arc-partial", "certified-arc-full", "certified-arc-small", "certified-arc-near-frame", "certified-arc-skew",
        "certified-arc-nonunit", "certified-arc-parallel", "certified-arc-large-sweep", "certified-arc-reversed",
        "certified-arc-zero-sweep", "certified-arc-zero-radius", "certified-arc-invalid",
        "certified-axis-valid", "certified-axis-almost", "certified-axis-oblique", "certified-axis-collapsed",
        "sweep-record-line", "sweep-record-line-zero", "sweep-record-invalid-interval", "sweep-record-reversed-interval", "sweep-record-nonfinite-interval",
        "sweep-record-polyline-partial", "sweep-record-polyline-full", "sweep-record-polyline-joint", "sweep-record-polyline-left", "sweep-record-polyline-right", "sweep-record-polyline-repeated",
        "sweep-record-circle-arc", "sweep-record-circle-full", "sweep-record-circle-long", "sweep-record-circle-skew",
        "sweep-record-spline-full", "sweep-record-spline-cut", "sweep-record-spline-cover", "sweep-record-spline-outside", "sweep-record-spline-snap", "sweep-record-spline-unclamped", "sweep-record-spline-unclamped-full", "sweep-record-spline-rational", "sweep-record-spline-signed",
        "sweep-record-ellipse-cut", "sweep-record-ellipse-full", "sweep-record-ellipse-long", "sweep-record-ellipse-seam", "sweep-record-ellipse-negative", "sweep-record-ellipse-skew", "sweep-record-intersection",
        "sweep-record-ellipse-two-turns", "sweep-record-ellipse-narrow", "sweep-record-ellipse-near-full", "sweep-record-ellipse-small-excess",
        "sweep-path-project-quarter", "sweep-path-project-reversed", "sweep-path-project-full", "sweep-path-project-small-angle",
        "sweep-path-project-oblique", "sweep-path-project-start-axis", "sweep-path-project-end-axis", "sweep-path-project-zero-axis",
        "sweep-path-straight-single", "sweep-path-straight-chain", "sweep-path-straight-back", "sweep-path-straight-bent",
        "sweep-path-straight-bent-loose", "sweep-path-straight-apart", "sweep-path-straight-gap-boundary", "sweep-path-straight-length-boundary",
        "sweep-path-straight-short", "sweep-path-straight-off-line-boundary", "sweep-path-straight-empty",
        "sweep-path-meets-inside", "sweep-path-meets-outside", "sweep-path-meets-boundary",
        "sweep-path-agreement-same", "sweep-path-agreement-shifted", "sweep-path-agreement-flipped", "sweep-path-agreement-raised",
        "sweep-path-agreement-larger", "sweep-path-agreement-tilted", "sweep-path-agreement-undecided",
        "sweep-path-angle-inside", "sweep-path-angle-uncertain", "sweep-path-angle-outside",
        "sweep-path-circular-open", "sweep-path-circular-reframed", "sweep-path-circular-full", "sweep-path-circular-twice",
        "sweep-path-circular-raised", "sweep-path-circular-tilted", "sweep-path-circular-gap", "sweep-path-circular-boundary", "sweep-path-circular-empty",
        "sweep-path-join-open", "sweep-path-join-frame", "sweep-path-join-longest", "sweep-path-join-tie", "sweep-path-join-twice",
        "sweep-path-join-raised", "sweep-path-join-gap", "sweep-path-join-wrong-closure", "sweep-path-join-undecided", "sweep-path-join-empty",
        "sweep-profile-joins-tangent", "sweep-profile-joins-three", "sweep-profile-joins-elevated", "sweep-profile-joins-kink",
        "sweep-profile-joins-apart", "sweep-profile-joins-gap-boundary", "sweep-profile-joins-turn-boundary", "sweep-profile-joins-length-boundary",
        "sweep-profile-joins-negative", "sweep-profile-joins-zero-turn", "sweep-profile-joins-wide", "sweep-profile-joins-axis-zero",
        "sweep-profile-joins-back", "sweep-profile-joins-empty",
        "sweep-profile-segments-open", "sweep-profile-segments-three", "sweep-profile-segments-back", "sweep-profile-segments-closed", "sweep-profile-segments-single",
        "sweep-profile-segments-open-boundary", "sweep-profile-segments-too-near", "sweep-profile-segments-turn-boundary", "sweep-profile-segments-unsupported",
        "sweep-profile-loop-square", "sweep-profile-loop-open", "sweep-profile-loop-circle", "sweep-profile-loop-gap-boundary", "sweep-profile-loop-empty",
        "sweep-profile-plane-square", "sweep-profile-plane-edge-on", "sweep-profile-plane-warped-loose", "sweep-profile-plane-warped-tight",
        "sweep-profile-plane-circle", "sweep-profile-plane-rational", "sweep-profile-plane-signed", "sweep-profile-plane-control-outside", "sweep-profile-plane-empty",
        "sweep-profile-slab-above", "sweep-profile-slab-close", "sweep-profile-slab-outside-footprint", "sweep-profile-slab-warped-retained",
        "sweep-profile-slab-warped-away", "sweep-profile-slab-circle", "sweep-profile-slab-rational", "sweep-profile-slab-linear",
        "sweep-profile-placement-line", "sweep-profile-placement-turn", "sweep-profile-placement-oblique", "sweep-profile-placement-axis-zero",
        "sweep-profile-placement-mixed-before", "sweep-profile-placement-mixed-inside", "sweep-profile-placement-mixed-three", "sweep-profile-placement-mixed-backwards",
        "sweep-body-disc-cap", "sweep-body-disc-open", "sweep-body-disc-three", "sweep-body-disc-spatial", "sweep-body-short-edge",
        "sweep-body-rectangle", "sweep-body-annulus", "sweep-body-shifted", "sweep-body-open-section",
        "sweep-placed-straight-follow", "sweep-placed-straight-translate", "sweep-placed-straight-upright", "sweep-placed-straight-up-invalid",
        "sweep-placed-weak-straight", "sweep-placed-arc-single", "sweep-placed-arc-pair", "sweep-placed-arc-closed", "sweep-placed-mixed",
        "sweep-placed-translate-spline", "sweep-placed-translate-mixed", "sweep-placed-translate-kink",
        "sweep-placed-unproved-follow", "sweep-placed-unproved-translate", "sweep-placed-disjoint", "sweep-placed-closure-gap",
        "sweep-placed-follow-planar", "sweep-placed-follow-spatial", "sweep-placed-follow-closed", "sweep-placed-upright-spatial",
        "sweep-placed-upright-arc", "sweep-placed-upright-start-parallel", "sweep-placed-upright-interior-parallel",
        "sweep-support-linear-cylinder", "sweep-support-bent-tube", "sweep-support-orbit-cylinder", "sweep-support-orbit-cone",
        "sweep-support-orbit-sphere", "sweep-support-orbit-torus", "sweep-support-orbit-free",
        "sweep-support-witness-bent-tube", "sweep-support-witness-orbit-torus",
        "procedural-path-sweep-arc", "procedural-path-sweep-line-arc", "procedural-path-sweep-spatial-arcs",
        "procedural-path-sweep-joint",
        "screw-sweep-definition-constant", "screw-sweep-definition-radial",
        "screw-sweep-form-constant", "screw-sweep-form-radial", "screw-sweep-form-single",
        "screw-sweep-body-constant", "screw-sweep-body-radial", "screw-sweep-body-multi-turn",
        "screw-sweep-retained",
        "screw-sweep-implicit-iso", "implicit-iso-fixed-u", "implicit-iso-fixed-v", "implicit-iso-clamped-u",
        "implicit-iso-clamped-v", "implicit-iso-rational", "implicit-iso-crease-left", "implicit-iso-crease-right",
        "surface-piece-bounds-polynomial", "surface-piece-bounds-rational", "surface-piece-bounds-invalid",
        "curve-piece-bounds-rational",
        "brep-vertex-clearance", "brep-edge-clearance", "brep-vertex-tolerance", "brep-edge-use-vertex-gaps",
        "brep-tolerance-growth", "brep-tolerance-scopes",
        "brep-boolean-tolerances", "brep-topology-predicates", "brep-touching-closure",
        "brep-volume-enclosure",
        "brep-structural-validation", "brep-outward-validation",
        *(f"brep-validation-{case}-{level}" for case in range(6) for level in range(3)),
        *(f"brep-validation-wide-vertex-{case}" for case in range(5)),
        *(f"brep-validation-wide-edge-{case}" for case in range(3)),
        *(f"brep-validation-boundary-{case}-{level}" for case, level in
          [(0, 2), (6, 2), (11, 2), (13, 0), (13, 1), (13, 2), (16, 2)]),
        *(f"brep-shell-connectivity-{case}" for case in range(9)),
        "brep-shell-containment", "brep-shell-containment-validity",
        "brep-face-loop-validation",
        "brep-face-boundary-coincidence",
        *(f"brep-face-boundary-pairing-{case}" for case in (0, 5, 6, 11, 13, 14, 15, 16, 17, 18)),
        "brep-face-support-validation",
        *(f"spline-surface-control-pole-{case}" for case in range(7)),
        *(f"spline-surface-control-grid-{case}" for case in range(5)),
        *(f"spline-surface-control-net-{case}" for case in range(4)),
        *(f"spline-surface-base-geometry-{case}" for case in range(10)),
        *(f"brep-spline-surface-base-geometry-{case}" for case in range(2)),
        *(f"analytic-surface-geometry-{name}-{case}" for name, count in
          [("cylinder", 5), ("cone", 5), ("sphere", 6), ("torus", 8)] for case in range(count)),
        *(f"analytic-surface-parameterization-{case}" for case in range(5)),
        *(f"frame-axis-validation-{case}" for case in range(7)),
        *(f"plane-surface-validation-{case}" for case in range(8)),
        *(f"linear-extrusion-validation-{case}" for case in range(7)),
        *(f"curve-parallel-tangents-{case}" for case in range(8)),
        *(f"extrusion-profile-tangency-{case}" for case in range(4)),
        *(f"extrusion-profile-layout-{case}" for case in range(6)),
        *(f"extrusion-exact-profile-{case}" for case in range(3)),
        *(f"extrusion-profile-orientation-{case}" for case in range(12)),
        *(f"extrusion-angular-validation-{case}" for case in range(11)),
        *(f"extrusion-mapped-spline-{case}" for case in range(6)),
        *(f"extrusion-hyperbolic-{case}" for case in range(5)),
        *(f"extrusion-mapped-validation-{case}" for case in range(8)),
        *(f"extrusion-point-drop-{case}" for case in range(5)),
        *(f"extrusion-point-inversion-{case}" for case in range(3)),
        *(f"extrusion-plane-section-{case}" for case in range(8)),
        *(f"extrusion-pair-section-{case}" for case in range(7)),
        *(f"extrusion-recognition-{case}" for case in range(8)),
        *(f"untrim-{case}" for case in ("sheet-all", "sheet-selected", "sheet-outer-kept", "sheet-outer-all",
                                        "block-isolated", "block-outer-kept", "block-shared-refused", "cylinder-window",
                                        "sheet-empty-refused", "sheet-outer-edge-refused", "block-outer-all")),
        *(f"mesh-simplify-{case}" for case in ("sheet", "sphere", "vertex-order", "triangle-order", "empty")),
        *(f"certified-curve-gap-{case}" for case in ("line", "reversed", "spike", "empty", "rational", "crease", "face-line",
                                                   "face-bow", "face-ellipse", "face-circle")),
        *(f"certified-curve-gap-homogeneous-{case}" for case in ("stored", "negative", "mixed", "zero", "pole", "break")),
        *(f"trim-image-gap-{case}" for case in ("speed", "bow", "backtrack", "short", "drop-jump", "empty")),
        *(f"brep-edge-geometry-{case}" for case in range(8)), "brep-edge-geometry-bounds",
        *(f"brep-edge-trim-{case}" for case in range(4)),
        *(f"brep-edge-trim-periodic-{case}" for case in range(3)),
        *(f"brep-edge-trim-pole-turn-{case}" for case in range(7)),
        *(f"brep-edge-radial-order-{case}" for case in range(4)),
        *(f"brep-edge-sector-consistency-{case}" for case in range(6)),
        *(f"spline-interior-knot-{case}" for case in range(8)),
        *(f"spline-trim-knot-{case}" for case in range(4)),
        *(f"spline-low-speed-{case}" for case in range(9)),
        *(f"spline-small-radius-{case}" for case in range(9)),
        *(f"spline-trim-image-radius-{case}" for case in range(3)),
        *(f"spline-coincident-controls-{case}" for case in range(7)),
        *(f"brep-edge-radius-tangent-end-{case}" for case in range(2)),
        "brep-face-pole-validation",
        "brep-face-vertex-uses",
        "brep-face-vertex-use-sphere",
        "brep-vertex-validity-point-loop",
        *(f"brep-vertex-validity-{case}" for case in range(6)),
        *(f"brep-loop-closure-{case}" for case in range(6)),
        *(f"brep-loop-support-side-{case}" for case in range(4)),
        *(f"brep-loop-support-side-sphere-{case}" for case in range(2)),
        *(f"brep-loop-trim-closure-{case}" for case in range(4)),
        "brep-loop-trim-closure-poles",
        *(f"brep-loop-uv-bridge-{case}" for case in range(5)),
        "brep-uv-sector-plane",
        "brep-uv-sector-sphere",
        "brep-uv-sector-sphere-turned",
        "brep-uv-sector-torus",
        "brep-uv-sector-torus-crossed",
        "brep-face-seam-validation-plane", "brep-face-seam-validation-full-cylinder",
        "brep-face-seam-validation-full-torus", "brep-face-seam-validation-near", "brep-face-seam-validation-separated",
        "brep-face-seam-validation-point-loop-torus", "brep-face-seam-validation-concave", "brep-face-seam-validation-concave-vertices",
        "brep-face-seam-validation-torus-complement", "brep-face-seam-validation-torus-local-patch",
        "face-tool-affine", "face-tool-short", "face-tool-away", "face-tool-hole", "face-tool-recovered",
        "face-tool-spline-tool", "face-tool-saddle", "face-tool-corner-contact", "face-tool-two-saddles",
        "surface-feet-plane", "surface-feet-spline", "surface-feet-saddle", "surface-feet-cylinder", "surface-feet-cone", "surface-feet-sphere",
        "surface-feet-torus", "ops-surface-gaps-plane", "ops-surface-gaps-spline", "ops-surface-gaps-cylinder",
        "loop-pole-south", "loop-pole-north",
        "loop-containment-outer-inside", "loop-containment-outer-outside", "loop-containment-outer-edge",
        "loop-containment-curved-inside", "loop-containment-curved-edge", "loop-containment-inner-inside",
        "loop-containment-inner-outside", "loop-containment-inner-edge", "loop-containment-recovered", "loop-containment-point",
        "poly-properties-cube", "poly-properties-cube-reversed", "poly-properties-cube-extra",
        "poly-properties-tetra", "poly-properties-tetra-reversed",
        "poly-properties-triangle", "poly-properties-tetra-open",
        "turn-parallel", "turn-diagonal", "turn-sloped", "turn-half", "turn-flipped", "turn-along",
        "turn-side", "turn-bad", "turn-zero", "turn-oblique", "turn-almost-axis",
        "meet-touch", "meet-contained", "meet-below", "meet-equal", "meet-near", "meet-apart", "meet-invalid", "meet-nan",
        "plane-wave", "plane-twisted", "plane-loose", "plane-slight", "plane-collinear", "plane-point", "plane-circle",
        "plane-ellipse", "plane-rational", "plane-bad-weight", "plane-overflow", "plane-empty",
        "wall-exterior", "wall-bore", "wall-bore-flipped", "wall-wrong-side", "wall-clear", "wall-across", "wall-limit",
        "wall-past-limit", "wall-oblique", "joints-plain", "joints-open", "joints-subinterval", "joints-rational",
        "joints-periodic", "joints-expanded-interval", "insert-plain", "insert-existing", "insert-rational", "edit-invalid",
        "split-plain", "split-exact", "split-snap", "split-unsnapped", "split-rational", "face-plane", "face-plane-corner",
        "face-saddle", "face-fold", "face-cylinder", "face-invalid", "remove-restored", "remove-required", "remove-loose", "remove-zero",
        "degree-raised", "degree-identical", "degree-back", "degree-required", "degree-loose", "degree-twice", "degree-rational",
        "certificate-invalid", "bound-linear", "bound-elevated", "bound-translated", "bound-thin", "bound-subnormal",
        "hausdorff-return", "hausdorff-return-reverse", "hausdorff-both", "hausdorff-contained", "hausdorff-same", "hausdorff-short",
        "hausdorff-left", "hausdorff-invalid", "interp-on", "interp-off", "interp-empty", "interp-periodic", "interp-subnormal",
        "interp-invalid", "fit-single", "fit-joined", "fit-straight", "fit-invalid",
        *(f"curve-ray-{case}" for case in ("forward", "away", "trim", "cubic", "circle", "invalid")),
        *(f"curve-deviation-{case}" for case in ("parallel", "offset-cubic", "rational", "plane", "cylinder", "offset-error", "invalid")),
        *(f"planar-spline-{case}" for case in ("tilted", "linear", "linear-keep", "point", "flipped", "split-3", "split-4",
            "split-8", "split-invalid")),
        *(f"bounded-projection-{case}" for case in ("forward", "reverse", "eligibility", "edge-batch", "ellipse", "circle-arc", "edge-on")),
        *(f"conic-recognition-{case}" for case in ("full-circle", "partial-circle", "tilted-circle", "perturbed", "labelled", "label-eligibility")),
        *(f"fit-planar-{case}" for case in ("natural", "periodic", "natural-5", "periodic-6", "fallback", "projected", "edge-on", "invalid")),
        *(f"hatch-{case}" for case in ("polygon", "reflex-vertex", "signed-phase", "gaps-only", "disk", "annulus",
            "annulus-dots", "oblique", "invalid", "presets-dot")),
        *(f"affine-operations-{case}" for case in ("maps", "points", "pivot", "bounds", "planes", "regularity", "quads", "invalid")),
        *(f"profile-{case}" for case in ("polygon", "circle", "ellipse", "parabola", "hyperbola", "degree-nine", "grouping", "refusals")),
        *(f"cell-lattice-{case}" for case in ("hexagon", "square", "triangle", "hex-circles", "square-circles",
            "pentagons", "heptagons", "defaults", "refusals")),
        *(f"cell-field-{case}" for case in ("whole-rectangle", "whole-margin", "whole-nested", "whole-circle-margin",
            "free-hole", "free-split", "free-circle-circle", "free-square-circle", "free-conic", "whole-keepout",
            "whole-default-round", "empty", "refusals")),
        *(f"cell-field-snap-{case}" for case in ("aligned", "outset", "inset", "collapsed", "merged-step", "round-hole",
            "mixed", "square", "triangle", "notched", "cubic-hole")),
        *(f"profile-lift-{case}" for case in ("line", "arc", "arc-backwards", "conic", "bezier-nine", "arc-window")),
        "profile-ray-sweep", "profile-topology-split", "profile-topology-admission",
        *(f"profile-prism-{case}" for case in ("tilted-box", "annulus", "semicircle", "rational", "refusals", "symmetric")),
        *(f"sheet-read-{case}" for case in ("disc", "disc-below", "holes", "separate", "refusal-tilted")),
        *(f"sheet-edge-{case}" for case in ("spline-reversed", "conic-trim", "rational-cubic-refused", "retrace-refused",
                                          "off-plane-refused", "endpoint-refused")),
        *(f"region-boolean-{case}" for case in ("overlap-union", "overlap-intersection", "shared-edge-difference",
            "coincident", "disjoint", "ring-and-island", "ellipse-hole", "ellipse-notch", "ellipses-union",
            "cubic-half", "circle-slice", "tiny-hole", "touching-corner")),
        *(f"compound-prism-{case}" for case in ("overlap", "contained", "ring-and-island", "offset-ellipse",
            "touching-corner", "tangent-circles")),
        *(f"prism-section-{case}" for case in ("cylinder", "origin-far", "origin-unresolvable", "too-wide",
            "box", "ring", "drilled", "displaced-wall", "short-wall", "tapered", "concave", "tilted-axis", "tilted-prism")),
        *(f"prism-equivalent-{case}" for case in ("drilled-twin", "wider-hole", "moved", "tilted-twin", "different-axis",
            "cylinder-seam", "inconclusive")),
        "profile-recognition-circles", "profile-recognition-winding", "profile-loop-placement",
        *(f"profile-recognition-ellipse-{case}" for case in ("quarters", "quarters-inclined", "three", "four", "far", "inclined",
            "changed-weight", "changed-apex", "changed-vertex", "mixed", "twice", "far-asymmetric")),
        *(f"profile-recognition-conic-{case}" for case in ("w02", "w05", "w08", "reverse", "quarter", "near-parabolic",
            "hyperbolic", "lost-displacement", "degenerate")),
        *(f"path-export-{case}" for case in ("circle", "elliptic-loop", "cw-arc", "mixed-closed", "fragmented", "long-arc",
            "large-center", "grid-arc", "grid-line-refusal", "phase-refusal", "conic-fallback", "ellipse-fallback",
            "bezier", "closed-polyline", "refuse-prefit", "bad-input")),
        *(f"export-bounds-{case}" for case in ("circle", "ellipse", "points", "open", "closed", "diagonal",
            "same-points", "duplicate-seam", "terminal-bulge", "underflow", "budget", "overturn")),
        "path-export-bulged-extrema", "path-export-transforms",
        *(f"profile-fit-{case}" for case in ("hexagon", "tight-circle", "circle", "reversed-circle", "double-winding",
            "uneven-circle", "deviant-node", "joined-square", "square-corner", "clamped-join", "empty")),
        *(f"planar-read-{case}" for case in ("line", "circle", "arc", "flat-spline", "reversed-spline", "tilted-spline",
            "tilted-parallel-refusal", "end-gap", "low-weight", "box-batch")),
        "profile-fit-flange",
        *(f"planar-mesh-{case}" for case in ("hole", "order", "crossing-holes", "concave", "collinear", "overlap", "abut",
            "island", "bridge", "point-touch", "coincident", "slanted", "invalid-short", "invalid-finite", "invalid-empty", "invalid-region")),
        *(f"quality-mesh-{case}" for case in ("default", "invalid-chord", "invalid-size", "invalid-angle")),
        *(f"mesh-placement-{case}" for case in ("original", "moved", "coverage")),
        *(f"nurbs-grid-{case}" for case in ("bumpy-u", "bumpy-v", "capped-u", "stepped-v", "rational", "twist", "window")),
        *(f"nurbs-trim-{case}" for case in ("disk", "hole", "reverse", "tiny", "reflex", "cylinder", "torus", "pole")),
        "nurbs-foot-0", "nurbs-foot-1", "nurbs-foot-2", "nurbs-foot-side", "nurbs-deviation-lifted",
        *(f"indexed-planar-{case}" for case in ("hole", "reverse", "oblique", "two-holes", "reflex", "invalid-index",
            "invalid-hole", "invalid-outline", "outside-hole", "bridge-stalled")),
        "prism-cut-cylinder-incidence", "prism-cut-distant", "prism-cut-classification", "prism-cut-validation",
        *(f"outline-{case}" for case in ("round", "as-arc", "backwards", "tiny", "flat-and-point", "stretch", "silhouette-spline",
            "snap", "arcs", "coincidence", "ellipse-evaluate", "near")),
        *(f"outline-stretch-{case}" for case in ("box-top", "box-bottom", "box-diagonal", "box-opposite", "cylinder",
            "sheet-front", "sheet-back", "saddle", "special")),
        *(f"face-silhouette-{case}" for case in ("box", "cylinder-side", "cylinder-end", "cylinder-oblique", "cone-side",
            "cone-end", "frustum-oblique", "sphere-translated", "cylinder-sector", "sphere-sector", "sphere-patches")),
        *(f"torus-silhouette-{case}" for case in ("axis", "axis-reversed", "side", "oblique", "near-axis",
            "sector-axis", "sector-oblique")),
        *(f"freeform-silhouette-{case}" for case in ("hole", "full", "weighted-chart", "closed", "no-contour")),
        *(f"projected-track-{case}" for case in ("cross", "overlap", "near-chords", "self", "disjoint", "wire-around-rectangle")),
        *(f"projected-visibility-{case}" for case in ("rectangle", "window", "boundary", "near-depth", "hidden-beats-boundary", "sphere")),
        *(f"projected-scene-{case}" for case in ("box", "sphere", "placements")),
        *(f"projected-coverage-{case}" for case in ("same-depth", "behind", "hidden-duplicates", "gap", "tiled", "curved")),
        *(f"projected-shadow-{case}" for case in ("screen-box", "in-front", "depth-dip", "folded-arc", "definite-priority")),
        *(f"projected-budget-{case}" for case in ("panel", "repeated-silhouettes", "empty-and-placements")),
        *(f"projected-center-{case}" for case in ("100000", "10000000", "extent")),
        *(f"projected-trim-samples-{case}" for case in ("coarse", "default", "fine", "limits")),
        *(f"projected-workers-{case}" for case in ("mixed", "limits")),
        *(f"projected-analytic-ray-{case}" for case in ("cylinder-cross", "cylinder-grazing", "cylinder-miss",
                                                        "cone-flank", "cone-beyond-trim", "torus-hole", "torus-tube", "thin-torus")),
        *(f"developed-panel-{case}" for case in ("plane", "cylinder-out", "cylinder-in", "cone", "cone-hole", "refusals")),
        *(f"sheet-layout-{case}" for case in ("roll", "sharp", "hem", "ring", "rigid", "refusals")),
        *(f"sheet-fold-{case}" for case in ("roll", "sharp", "hem", "ring", "cone", "roots")),
        *(f"sheet-relief-{case}" for case in ("keep", "notch", "slot", "unrelieved", "round", "round-flipped",
                                             "square", "square-flipped", "tear", "refusal")),
        "sheet-rip-lap",
        *(f"sheet-rip-{case}" for case in ("straight", "notch-middle", "notch-side", "arc-sampled", "arc-exact",
                                           "roll", "self-tube", "cone", "varying", "refusals")),
        *(f"sheet-hermite-{case}" for case in ("line", "extended-line", "circle", "ellipse", "polyline", "quarter",
                                               "quarter-trimmed", "polynomial", "nonclamped", "refusals", "cubics", "subdivision")),
        *(f"certified-projected-pair-{case}" for case in ("equal", "equal-zero", "narrow", "wide", "cutoff-one", "cutoff-empty",
                                                          "cutoff-two", "rounded-refusal", "rounded-band", "continuous", "deduplicate",
                                                          "clipped", "rational", "oblique", "turning")),
        *(f"certified-projected-single-{case}" for case in ("affine", "affine-slack", "affine-excluded", "affine-accepted", "affine-cutoff",
                                                            "disjoint-domain", "collapsed", "interior", "two-interiors", "non-dyadic",
                                                            "knot", "rational-interior", "hermite", "hermite-boundary", "ellipse", "unclamped")),
        *(f"certified-ellipse-all-{case}" for case in ("original", "excluded", "edge-on", "corners", "interior",
                                                       "interior-oblique", "interior-rotated", "stationary-end", "projected-circle")),
        *(f"geodesic-offset-{case}" for case in ("plane-left", "plane-right", "cylinder-left", "cylinder-right",
          "sphere-left", "sphere-right", "cylinder-seam-left", "cylinder-seam-right", "plane-exit-left", "plane-exit-right",
          "zero-distance", "negative-distance", "nan-distance", "zero-tolerance", "infinite-tolerance", "ops-plane")),
        "editpoints-linear", "editpoints-cubic", "editpoints-start", "editpoints-end", "editpoints-both", "editpoints-two",
        "editplanes-both", "editplanes-free", "editplanes-skip", "editpoints-invalid", "closed-linear", "closed-cubic",
        "rebuild-same", "rebuild-compact", "rebuild-linear", "rebuild-constant", "rebuild-invalid",
        "edgefit-trim", "edgefit-free", "edgefit-refuse", "edgefit-roundoff", "edgefit-strict", "edgefit-rational",
        "cv-uniform", "cv-reduced", "cv-line", "cv-move-open", "cv-move-first", "cv-move-copy", "cv-move-nonuniform",
        "cv-move-unwrapped", "cv-move-irregular", "cv-move-polyline", "cv-period-tests", "cv-stretch-length", "cv-stretch-both",
        "cv-stretch-uniform", "cv-stretch-plane", "cv-stretch-periodic", "cv-stretch-empty", "cv-invalid",
        "curvature-arc", "curvature-arc-middle", "curvature-cusp", "curvature-cusp-middle", "curvature-crease",
        "curvature-crease-middle", "curvature-empty", "curvature-one", "curvature-invalid",
        "curvature-edge-open", "curvature-edge-closed", "curvature-edge-open-middle", "curvature-edge-closed-middle",
        "iso-cylinder", "iso-cylinder-middle", "iso-cylinder-reverse-v", "iso-cylinder-opposite",
        "iso-pole", "iso-pole-middle", "iso-crease", "iso-crease-middle", "iso-invalid",
        "ops-curvature-edge-open", "ops-curvature-edge-closed", "ops-curvature-edge-circle", "ops-curvature-edge-invalid",
        "ops-iso-cylinder", "ops-iso-pole", "ops-iso-crease", "ops-iso-cylinder-reverse-v", "ops-iso-invalid",
        "ops-curvature-circle", "ops-curvature-ellipse", "ops-curvature-full", "ops-curvature-line",
        "ops-curvature-two-turn-bounds", "ops-curvature-short-bounds",
        "ops-curvature-single-parameter", "ops-curvature-straight", "ops-curvature-polyline", "ops-curvature-weighted",
        "ops-curvature-max", "ops-curvature-invalid", "ops-curvature-conic-limits",
        "point-side-front", "point-side-back", "point-side-tolerance", "point-side-exterior", "point-side-exterior-in-plane",
        "point-side-turned-front", "point-side-turned-back", "point-side-turned-on", "point-side-pole", "point-side-saddle",
        "point-principal-plane", "point-principal-sphere", "point-principal-pole", "point-principal-cylinder",
        "point-principal-saddle-center", "point-principal-saddle", "point-principal-saddle-turned",
        "point-principal-saddle-outside-trim", "point-face-invalid", "ops-principal-wall", "ops-principal-top",
        "ops-principal-bottom", "ops-principal-trimmed-saddle", "ops-principal-status",
        "section-sphere-u", "section-sphere-v", "section-sphere-oblique", "section-cylinder-u", "section-cylinder-v",
        "section-cylinder-oblique", "section-graph", "section-graph-backward", "section-saddle", "section-degenerate",
        "seam-graph", "seam-opposed", "seam-same-graph-opposed", "seam-gap-angle", "seam-parallel-normal", "seam-reversed-part", "seam-cusp-stations",
        "seam-invalid", "seam-between-bodies", "seam-edge", "seam-edge-samples",
        "seam-max-angle-tilted", "seam-max-angle-opposed", "seam-max-angle-start", "seam-max-angle-end",
        "seam-max-angle-minimum-count", "seam-max-angle-insufficient", "seam-angle-roundoff", "seam-angle-comparison",
        "seam-max-angle-box", "seam-report-box-all", "seam-report-box-selection", "seam-report-box-crease",
        "seam-report-box-loose", "seam-report-box-not-decided", "seam-report-invalid", "seam-report-graph-g1",
        "seam-report-graph-g2", "seam-report-graph-g3", "seam-report-graph-g4",
        "overlap-partial", "overlap-reversed", "overlap-offset", "overlap-apart", "overlap-point",
        "overlap-broken", "overlap-joined", "overlap-before-break",
        "overlap-closed", "overlap-shifted-seam", "overlap-reversed-loop", "overlap-below-sagitta", "overlap-above-sagitta",
        "overlap-directed", "overlap-asymmetric",
        "sheets-partial", "sheets-raised", "sheets-ordered", "sheets-unproved", "sheets-invalid",
        "contact-regions-grazing", "contact-regions-separated", "contact-regions-within", "contact-regions-larger",
        "contact-regions-beyond-larger", "contact-regions-floor", "contact-regions-beyond-floor",
        "contact-regions-ball-separated", "contact-regions-ball-within", "contact-regions-nan",
        "contact-crossing-capped", "contact-crossing-local", "contact-crossing-ball", "contact-coincidence-rule",
        "proto-vertex-lookup", "proto-vertex-combine", "proto-vertex-transfer", "proto-vertex-sweep",
        "proto-placement-planes", "proto-placement-swapped", "proto-placement-too-far", "proto-placement-already-there",
        "proto-placement-parallel", "proto-placement-sphere", "proto-placement-cylinder", "proto-placement-cone",
        "proto-loop-long-absorbed", "proto-loop-long-split", "proto-loop-short-absorbed", "proto-loop-short-discarded",
        "proto-loop-fixed-line", "proto-loop-fixed-bulge", "proto-loop-moved-absorption",
        "proto-loop-new-overlap", "proto-loop-existing-overlap",
        "planar-length-left", "planar-length-right", "planar-length-trimmed", "planar-length-winding",
        "planar-length-knot-end", "planar-length-stationary", "planar-length-line",
        "proto-edge-lookup-reverse-identical", "proto-edge-lookup-same-shape", "proto-edge-lookup-different-shape",
        "proto-edge-lookup-different-ends", "proto-edge-combine", "proto-edge-overlap-group", "proto-definition-dominates",
        "proto-edge-split-end", "proto-edge-split-near-end", "proto-edge-split-definition-zone", "proto-edge-split-mixed",
        "proto-edge-split-crossing", "proto-edge-split-tee", "proto-edge-split-shared-end",
        "proto-edge-overlap-forward", "proto-edge-overlap-reverse", "proto-edge-overlap-contained",
        "proto-edge-overlap-whole", "proto-edge-overlap-short",
        "proto-edge-contacts-disjoint", "proto-edge-contacts-disjoint-reversed", "proto-edge-contacts-mixed",
        "proto-edge-contacts-adjacent", "proto-edge-contacts-crosses-overlap",
        "proto-edge-contacts-retraced", "proto-edge-contacts-crosses-retrace",
        "proto-edge-face-crossing-transverse", "proto-edge-face-crossing-swapped",
        "proto-edge-face-crossing-tangent", "proto-edge-face-crossing-bulge",
        "certified-length-line", "certified-length-cubic", "certified-length-rational", "certified-length-floor",
        "face-curve-classification-crossing", "face-curve-classification-along", "face-curve-classification-reversed",
        "face-curve-classification-hole", "face-curve-classification-vertex-touch", "face-curve-classification-interior-graze",
        "curve-lies-on-face-top", "curve-lies-on-face-side", "curve-lies-on-face-inside", "curve-lies-on-face-above",
        "curve-lies-on-face-past-trim", "curve-lies-on-face-tilted", "curve-lies-on-face-near-steep", "curve-lies-on-face-shared-edge",
        "curve-lies-on-face-curved-interior", "curve-lies-on-face-curved-crossing", "curve-lies-on-face-curved-subinterval",
        "curve-lies-on-face-curved-hole", "curve-lies-on-face-curved-hole-edge", "curve-lies-on-face-curved-past-trim",
        "curve-lies-on-face-curved-rational-chart",
        "face-spatial-curve-intervals-curved-crossing", "face-spatial-curve-intervals-curved-subinterval",
        "face-spatial-trim-crossing", "face-spatial-trim-outer-enter", "face-spatial-trim-hole", "face-spatial-trim-hole-edge",
        "face-spatial-trim-mixed", "face-spatial-trim-transverse",
        "face-boundary-curves-bowl-forward", "face-boundary-curves-bowl-reversed", "face-boundary-curves-bowl-recovered",
        "face-boundary-curves-sphere-paired", "face-boundary-curves-sphere-uv",
        "edge-use-binormal-forward", "edge-use-binormal-reversed", "edge-use-binormal-clamped",
        "edge-use-binormal-missing-project", "edge-use-binormal-missing-recover",
        "edge-use-binormal-stationary-quadratic", "edge-use-binormal-stationary-cubic",
        "edge-use-binormal-sphere-seam-0", "edge-use-binormal-sphere-seam-1", "edge-use-binormal-sphere-pole-0", "edge-use-binormal-sphere-pole-1",
        "edge-use-binormal-folded-step",
        "surface-parameter-direction-skew", "surface-parameter-direction-zero", "surface-parameter-direction-dependent",
        "surface-parameter-direction-fold",
        "normalized-edge-use-spatial-forward", "normalized-edge-use-spatial-backward", "normalized-edge-use-uv-backward",
        "normalized-edge-use-uv-point", "normalized-edge-use-uv-project", "normalized-edge-use-uv-recover",
        "normalized-edge-use-spatial-knot", "normalized-edge-use-spatial-stationary", "normalized-edge-use-sphere-0",
        "normalized-edge-use-sphere-1", "normalized-edge-use-pole-projection",
        "edge-binormal-step-zero", "edge-binormal-step-planar", "edge-binormal-step-custom-plane",
        "edge-binormal-step-outside", "edge-binormal-step-fallback", "edge-binormal-step-sphere-0", "edge-binormal-step-sphere-1",
        "edge-radial-sector-box", "edge-radial-sector-box-step", "edge-radial-sector-box-failed-step", "edge-radial-sector-l-inner",
        "edge-radial-sector-l-outer", "edge-radial-sector-kink-narrow", "edge-radial-sector-kink-wide",
        "edge-radial-sector-cylinder-seam", "edge-radial-sector-lamina",
        "edge-sector-angle-box", "edge-sector-angle-box-step", "edge-sector-angle-box-failed-step", "edge-sector-angle-l-inner",
        "edge-sector-angle-l-outer", "edge-sector-angle-kink-narrow", "edge-sector-angle-kink-wide",
        "edge-sector-angle-cylinder-seam", "edge-sector-angle-lamina",
        "edge-loop-gap-closed-front", "edge-loop-gap-closed-back", "edge-loop-gap-authored-front", "edge-loop-gap-authored-back",
        "edge-loop-gap-projected-front", "edge-loop-gap-projected-back",
        "edge-loop-gap-spline-projected-front", "edge-loop-gap-spline-projected-back",
        "edge-face-gap-front", "edge-face-gap-back", "surface-gap-trimmed-peak", "surface-gap-stop-early",
        "surface-gap-boundary", "surface-gap-own-surface", "surface-gap-spline-grid", "surface-gap-spline-grid-stop", "surface-gap-plane-grid",
        "radial-class-shared-first", "radial-class-shared-second",
        "radial-class-other-inside", "radial-class-other-outside", "radial-class-other-first", "radial-class-other-second",
        "radial-class-other-near-inside", "radial-class-other-near-outside", "radial-class-other-near-coincident",
        "radial-class-curve-inside", "radial-class-curve-outside", "radial-class-curve-first", "radial-class-curve-second",
        "radial-class-curve-parallel",
        "radial-class-tangent-toward-material", "radial-class-tangent-away-from-material",
        "radial-class-curve-bend-inside", "radial-class-curve-bend-outside", "radial-class-lamina",
        "radial-class-zero-first-side", "radial-class-zero-mate-side", "plane-gap-asymmetric-over", "plane-gap-asymmetric-within",
        "plane-gap-rational-over", "plane-gap-rational-within", "plane-gap-rational-trimmed",
        "analytic-support-cylinder-reversed", "analytic-support-cylinder-radius", "analytic-support-cylinder-sliver",
        "analytic-support-cylinder-wider-box", "analytic-support-cylinder-tilted-axis", "analytic-support-cone-reversed",
        "analytic-support-cone-double-nappe", "analytic-support-cone-slope", "analytic-support-sphere-cap",
        "analytic-support-sphere-full-box", "analytic-support-sphere-torus-zero", "analytic-support-sphere-ring",
        "analytic-support-torus-reversed", "analytic-support-torus-axial-shift", "analytic-support-torus-degenerate-mix",
        "analytic-support-mixed-families", "radial-analytic-cylinder-same", "radial-analytic-cylinder-inner", "radial-analytic-cylinder-outer",
        "proto-face-pair-transverse", "proto-face-pair-coincident", "proto-face-pair-touch",
        "face-pair-discovery-transverse", "face-pair-discovery-coplanar", "face-pair-discovery-spline-hole",
        "face-pair-discovery-point", "face-pair-discovery-spline-remapped", "face-pair-discovery-spline-in-hole",
        "face-pair-discovery-spline-projective", "face-boundary-lamina-holed-sheet", "face-boundary-lamina-closed-box",
        "boundary-imprint-split-box-edge",
        "face-section-imprint-rectangle", "face-section-imprint-holed-bowl",
        "face-section-imprint-isolated-vertex", "face-section-imprint-boundary-strut", "face-section-imprint-interior-strut",
        "face-section-imprint-hole-bridge", "face-section-imprint-hole-bridge-pair",
        "closed-face-section-forward", "closed-face-section-reverse",
        "uv-loop-area-translated-square-forward", "uv-loop-area-translated-square-reverse",
        "uv-loop-area-thin-quarter-annulus-forward", "uv-loop-area-thin-quarter-annulus-reverse",
        "uv-loop-area-retraced-arc-forward", "uv-loop-area-retraced-arc-reverse",
        "face-uv-winding-holed-bowl", "face-uv-winding-with-vertex-loops",
        "inner-loop-section-hole-forward", "inner-loop-section-hole-reverse", "inner-loop-section-interior-strut",
        "spatial-loop-winding-bowl", "spatial-loop-winding-tiny-hole", "spatial-loop-winding-cylinder",
        "spatial-loop-seam-u-forward", "spatial-loop-seam-u-reverse", "spatial-loop-seam-both", "spatial-loop-seam-interior",
        "periodic-face-seams-centered", "periodic-face-seams-translated", "periodic-face-seams-crossed-cylinder",
        "periodic-edge-sides-torus", "periodic-edge-sides-crossed-cylinder",
        "periodic-face-seams-spatial-stations", "periodic-face-seams-hole-positive", "periodic-face-seams-hole-negative",
        "periodic-face-seams-hole-crossing", "periodic-face-seams-hole-two-crossing",
        "periodic-face-seams-spans-crossing", "periodic-face-seams-spans-two-crossing",
        "periodic-face-seams-hole-mixed", "periodic-face-seams-spans-mixed",
        "periodic-face-seams-hole-touching", "periodic-face-seams-spans-touching",
        "periodic-face-seams-hole-touching-negative", "periodic-face-seams-spans-touching-negative",
        "periodic-face-seams-retry-touching", "periodic-face-seams-retry-touching-negative",
        "periodic-face-seams-retry-spans-touching", "periodic-face-seams-retry-spans-touching-negative",
        "periodic-face-seams-concave-cylinder", "periodic-face-seams-concave-spans",
        "periodic-face-seams-concave-cylinder-vertices", "periodic-face-seams-concave-spans-vertices",
        "periodic-face-seams-concave-cylinder-shelf", "periodic-face-seams-concave-spans-shelf",
        "periodic-face-seams-retry-shelf", "periodic-face-seams-retry-spans-shelf",
        "periodic-face-seams-both-axes", "periodic-face-seams-both-axes-geometry",
        "periodic-face-seams-both-axes-staggered", "periodic-face-seams-both-axes-geometry-staggered",
        "periodic-face-seams-both-axes-holed", "periodic-face-seams-both-axes-geometry-holed",
        "proto-definition-offset", "proto-definition-shifted", "proto-definition-unrelated"},
    "blend-section-extension": {"round-high", "round-low", "round-swapped-reversed", "round-interior-knot",
                                "chamfer-high", "tiny", "g2-fixed", "g3-equal-area", "g4-fixed", "g2-weight-pole",
                                "g2-varying-equal-area", "spine-new-station", "spine-inside", "spine-across-station",
                                "spine-reversed", "spine-chamfer", "spine-g3", "spine-beyond-support", "spine-spline-support",
                                "face-g2-fixed", "face-g3-equal-area", "face-g2-varying-equal-area", "face-spine-new-station"},
    "surface-side-measures": {
        "diameter-plane", "diameter-quarter", "diameter-half", "diameter-pole", "diameter-axis",
        "length-plane-u", "length-plane-v", "length-empty", "length-arc-coarse", "length-arc-fine",
        "length-arc-backward", "length-conic", "length-short-far",
    },
    "planar-projection": {
        "drop-line-clipped", "drop-line-inside", "drop-line-miss", "drop-line-degenerate", "drop-rational",
        "drop-rational-subinterval", "drop-rational-far", "drop-rational-clamped",
        "recognition-orthogonal-cubic", "recognition-small-shear", "recognition-negative-domain",
        "recognition-large-shear", "recognition-twisted",
        "coverage-inside", "coverage-outside", "coverage-tilted", "coverage-far", "coverage-nearly-square", "coverage-touching",
    },
    "analytic-plane-queries": {
        "chart", "drop-closest-outside", "drop-normal", "drop-normal-miss", "drop-on-surface", "drop-distance-limit",
        "line-transverse", "line-outside", "line-near-edge", "line-short", "line-overlap", "line-overlap-reverse",
        "line-overlap-clipped", "line-parallel-near", "line-parallel-separate", "iso-const-u", "iso-const-v", "offset",
        "pair-crossing", "pair-touching", "pair-clipped-miss", "pair-coincident", "pair-parallel",
        "pair-coincident-disjoint", "pair-unbounded",
    },
    "seeded-surface-rays": {
        "head-on", "from-below", "short", "coplanar", "outside-oriented-box", "inside-oriented-box",
        "nearest-shallow", "reverse-shallow", "after-first-root", "limit-between-roots", "closely-spaced", "shallow-miss",
    },
    "local-surface-contacts": {
        "line-plane", "line-non-unit", "line-off-window", "line-off-patch", "line-left-root", "line-right-root",
        "line-near-tangent", "line-near-tangent-skew", "line-tangent-miss", "line-rational",
        "curve-left", "curve-right", "curve-no-local-root", "curve-near-tangent", "curve-near-tangent-skew",
        "curve-line-fallback",
    },
    "geometry-ray-index": {
        "mix-spline", "mix-polygon", "mix-outside-spline", "mix-skip-spline", "mix-skip-polygon",
        "mix-short", "mix-miss", "mix-any-polygon", "mix-any-spline",
        "trim-inside", "trim-hole", "trim-hole-rim", "trim-outer-rim", "trim-outside",
    },
    "polygon-ray-grid": {
        "contains-inside", "contains-notch", "contains-hole", "contains-hole-edge", "contains-outer-edge",
        "contains-notch-corner", "contains-loop-vertex", "contains-tolerant-edge", "contains-outside-edge",
        "ray-nearest", "ray-behind", "ray-short", "ray-at-limit", "ray-outside", "ray-parallel",
        "ray-notch", "ray-hole", "ray-hole-edge", "ray-reversed", "ray-any",
    },
    "setback-curvature": {"invalid-certificate"}
    | {f"{case}-{kind}" for case in ("bore", "cavity", "cone", "flat") for kind in ("patch", "certificate")}
    | {f"{case}-containment" for case in ("bore", "cavity", "cone")}
    | {f"{case}-{kind}" for case in ("leaves-bore", "crosses-bore", "kept-inside", "missing-tangency", "unclaimed-boundary", "two-sides")
       for kind in ("patch", "containment")} | {"two-sides-reversed", "two-sides-curvature"}
    | {f"{case}-{kind}" for case in ("torus-in", "torus-out", "torus-cross", "straight-in", "straight-out", "noncircular")
       for kind in ("round", "bound")},
    "setback-graph": {f"{name}-graph{suffix}" for name in ("box", "permuted")
                      for suffix in ("", *(f"-{i}" for i in range(6)))},
    "setback-sectors": {"substitution", "stable-slots", "threshold", "satisfied", "near-raw", "near-rounded",
                        "underflow", "dense-fan", "solve-raw", "solve-rounded", "fold"},
    "setback-certificate": {"orientation", "surface", "subdivision", "piece-order", "first-failure",
                            "bowl", "reversed", "seamed", "saddle", "twist", "fold"}
    | {f"product-{i}" for i in range(6)} | {f"base-{i}" for i in range(3)}
    | {f"term-{i}-{j}" for i in range(3) for j in range(5)} | {f"evaluated-{i}" for i in range(4)},
    "setback-qp": {f"{case}{sparse}-{mode}"
                   for case in ("coupled", "drop", "contradiction", "undetermined", "semidefinite", "dot-bound", "ties", "empty-order")
                   for sparse in ("", "-sparse") for mode in ("raw", "rounded")}
    | {"blocks-raw", "blocks-rounded"},
    "setback-corner": {
        "box-distances", "skew-distances", "four-distances", "zero-radius", "missing-edge", "same-line",
        "plane-height", "cylinder-height", "cone-height", "sphere-outside-height",
        "off-face", "ambiguous-face", "open-cycle", "wrong-end", "spring-parallel", "spring-behind", "spring-weight", "spring-antipodal",
        "clearance-near-clear", "clearance-near-refuse", "clearance-cross", "clearance-tangent", "clearance-far", "clearance-weight",
        "clearance-bore-inside", "clearance-bore-outside",
    } | {f"executive-section-{i}" for i in range(3)} | {f"clearance-bore-end-{i}" for i in range(3)}
    | {f"setback-section-{kind}" for kind in ("cylinder", "cone", "sphere")}
    | {f"{mode}-cycle" for mode in ("box", "permuted", "g2")}
    | {f"{mode}-{kind}-{i}" for mode in ("box", "permuted", "g2") for kind in ("input", "boundary") for i in range(3)}
    | {f"spring-{mode}-contact" for mode in ("plane", "cylinder", "cone", "sphere")}
    | {f"spring-{mode}-{end}-{kind}" for mode in ("plane", "cylinder", "cone", "sphere", "executive-0", "executive-1", "executive-2")
       for end in ("p", "q") for kind in ("curve", "u", "v")},
    "mesh-isoparametric-lines": {"isoparms-box", "isoparms-sphere", "isoparms-limits"},
    "bezier-curve-spans": {"rational", "jump", "quartic-fit", "quartic-split", "hermite"},
    "curve-subdivision": {"cubic-spans", "cubic-full", "cubic-compressed", "line-compressed", "rational-window",
                          "hermite", "missing-tolerance", "split-limit"},
    "analytic-curve-geometry": {"line", "line-clipped", "line-weighted", "line-constant", "rational-arc", "clipped-arc",
                                "full-circle", "major-arc", "ellipse-spline", "cubic-spline", "known-arc", "not-an-arc",
                                "exact-circle", "exact-ellipse", "exact-hyperbola", "exact-parabola"},
    "validation-gap-bounds": {"search-point", "search-box", "search-invalid", "search-overflow", "bilinear-gap",
                              "bilinear-offset", "rational-gap", "multicell-gap", "spike-gap"},
    "stitch-gap-bounds": {"bump", "rational", "reversed", "point-tiny", "conic-coefficients", "conic-ellipse", "conic-hyperbola",
                          "conic-parabola", "conic-line"},
    "primitive-outward": {"box", "box-origin", "box-slender", "box-tiny", "box-distant", "cylinder", "cylinder-origin",
                          "cylinder-slender", "cylinder-tiny", "sphere", "sphere-origin", "torus", "torus-near-horn",
                          "near-box", "wrong-origin", "wrong-kind", "zero-width", "nonfinite-width", "horn", "near-cylinder",
                          "wrong-radius", "negative-radius"},
    "healing-tolerances": {f"{case}-{group}" for case in
                           ("box", "small-box", "large-box", "loose-vertex", "lifted-edge", "edge-limit", "degenerate-edge", "wire")
                           for group in ("findings", "stats", "lengths", "loop-gaps", "edge-face-gaps", "vertex-edge-gaps",
                                         "vertex-face-gaps", "face-zones", "edge-zones", "vertex-zones")},
    "healing-topology": {f"{case}-{group}" for case in
                         ("cluster", "strict", "cell-boundary", "diagonal-boundary", "wire-join", "wire-retrim", "point-wire", "disjoint-pairs")
                         for group in ("pairs", "histogram", "vertices", "intervals")}
    | {f"{case}-{group}" for case in ("short-chain", "single-terminal", "closed-wire")
       for group in ("candidates", "result", "vertices", "intervals")}
    | {"lamina-short-result", "lamina-long-result"},
    "healing-degenerate-faces": {f"{case}-{group}" for case in
                                 ("ordinary", "thin-sheet", "thin-split", "mixed", "shared-edge", "point-loop", "sphere")
                                 for group in ("before", "candidates", "after", "positions")},
    "tangent-solid-slits": {f"right-{op}" for op in ("union", "reverse", "intersection", "box-difference", "post-difference")}
    | {f"{case}-union" for case in ("left", "side", "gap")}
    | {f"direct-{case}" for case in ("single", "chain", "isolated", "partial")},
    "support-spatial-queries": {"square", "parallel", "lean-positive", "lean-negative", "lean-start", "short", "no-room",
                                "past-positive", "past-negative", "past-capped", "inner", "convex", "rim", "tapered", "leaning-prism",
                                "box-all", "box-corner", "box-face", "box-empty", "cylinder-all", "cylinder-wall",
                                "polygon-all", "polygon-edge-zone", "polygon-face-zone", "polygon-vertex-zone", "polygon-empty"},
    "fillet-recognition": {"point", "line", "circular", "approximate", "cubic", "quintic", "septic", "piecewise", "radius",
                           "variable", "flat", "interior-mismatch", "crossed-axis", "radius-station", "variable-station",
                           "flat-station", "regular-boundary", "round-valid", "crossed-boundary", "round-refused", "folded-boundary",
                           "curved-boundary"},
    "fillet-face-recognition": {"round-default", "round-manifold", "round-permissive", "flat-default", "flat-permissive",
                                "cylinder-default", "cylinder-open-axis", "cylinder-closed-axis", "split-default", "split-variable",
                                "split-transverse", "split-no-lamina", "unclassified-ribs"},
    "draft-surface": {"side", "oblique", "top-refused", "pull-in-plane", "parallel", "beyond-hinge", "pin", "back-pull",
                      "axis-mismatch", "axis-in-plane", "closes", "cone", "hole", "sphere-refused"},
    "draft-spherical-bore": {f"{shape}-{case}" for shape in ("full", "half")
                             for case in ("one", "five", "reach", "tangent", "apart", "skew-cone", "eccentric-sphere")},
    "opening-floor-shells": {f"{prefix}{case}" for prefix in ("", "history-", "edge-history-")
        for case in ("rib-near", "rib-clear", "drafted-crossing", "drafted-clear")},
    "rounded-opening-shells": {"touch-refusal", *(f"{prefix}{case}" for prefix in
        ("", "input-", "section-", "face-origins-", "edge-origins-") for case in ("round-crossing", "round-clear"))},
    "prepared-face-queries": {"face-zone", "interior", "hole", "edge", "vertex", "outer", "off-chart",
                              "vertex-source", "vertex-owner", "edge-face", "edge-source", "edge-owner", "missing-trims",
                              "vertex-order", "ray-land", "ray-hole", "ray-rim", "ray-outside", "ray-return"},
    "surface-control-net-seeds": {"affine", "clipped", "skew", "collapsed", "folded", "coincident", "rational",
                                  "seam-high", "seam-low", "seam-interior", "global", "global-clipped",
                                  "maximum-leg", "maximum-global", "maximum-bowl-center", "maximum-plane", "maximum-plane-corner",
                                  "directed-global", "directed-clipped",
                                  "directed-reverse", "directed-seam", "stride-plane", "stride-clipped",
                                  "stride-singular", "stride-short", "stride-long", "stride-maximum", "stride-normal"},
    "curves-from-projections": {"tolerance", "cubic", "model-scale", "oblique", "disjoint", "parallel",
                               "antiparallel", "zero", "nonfinite"},
    "classified-curve-contacts": {*(f"{key}-{loop}" for key in ("crossing", "reverse", "tangent", "inside",
                                                               "corner", "boundary-run") for loop in (0, 1)),
                                  "reach-inside", "reach-along", "reach-across", "reach-stationary-inside",
                                  "reach-stationary-outside"},
    "intersection-through-point": {"middle", "interior-low", "interior-high", "near-start", "before-near",
                                     "near-end", "after-near", "extend-start", "extend-end", "local", "rational",
                                     *(f"{kind}-{part}" for kind in ("paired", "scaled-pair")
                                       for part in ("spatial", "first", "second"))},
    "three-surface-intersections": {"planes", "bowl", "rational", "reordered", "clipped", "collapsed",
                                      "edge-face", "edge-freeform"},
    "stationary-contacts": {"apex", "near-miss", "close", "swapped", "distant-knot", "clipped",
        "pole", "pole-swapped", "pole-near-miss", "mixed", "mixed-crossings"},
    "prepared-geometry": {"curve-polynomial", "curve-rational", "curve-stationary", "curve-unclamped", "mesh", "edges",
        "authored-pole-limit", "authored-pole-average", "authored-open-spline", "authored-zero-weight", "authored-reflected-revolution",
        "local-interior", "local-trimmed-edge", "local-trimmed-corner", "local-normal", "local-contact", "local-off-surface",
        "local-trough-left", "local-trough-right", "local-maximum-interior", "local-maximum-at-seed", "local-maximum-edge", "local-maximum-corner",
        "local-maximum-stationary-minimum", "parallel-mesh", "parallel-mesh-edges", "crease-closest", "crease-farthest",
        "cache-hole", "cache-anisotropic"},
    "crossing-offset-loops": {"whole-crossing", "whole-uncut", "whole-clear", "whole-tangent", "shell-crossing",
                              "shell-clear", "shell-tangent", "shell-closed-crossing", "notch-thin", "notch-touch", "notch-crossing"}
                             | {f"history-{case}" for case in ("shell-crossing", "shell-clear", "shell-closed-crossing", "notch-thin", "notch-crossing")},
    "draft-solid": {"front", "front-and-right", "oblique", "outward", "pin", "needle", "frustum", "bore", "both-walls",
                    "top-refused", "crossed-walls", "pin-affine", "bore-affine"},
    "offset-reach": {"box", "shear", "cylinder", "sheet", "constant", "narrowing", "local-raised", "local-tilted",
                     "local-apart", "local-unchanged", "local-pyramid", "local-cylinder", "local-round-plane",
                     "local-round-cylinder", "local-round-separated", "local-parallel-cylinders", "local-net-plane",
                     "local-net-tilted-floor"},
    "round-definition-offsets": {"line-out", "line-in", "line-collapse", "circle-positive", "circle-negative",
                                  "concave-positive", "concave-negative", "concave-collapse", "concave-index",
                                  "solid-line-index", "solid-chord-index", "chord-surface", "solid-line-out",
                                  "solid-line-in", "solid-line-deep", "solid-chord-out", "solid-chord-in", "solid-chord-deep",
                                  "solid-cylinder-in", "solid-sphere-out", "solid-sharp-boss-in", "solid-ring-index",
                                  "solid-ring-out", "solid-ring-in", "solid-ring-collapse", "solid-ring-past",
                                  *(f"owner-{i}" for i in range(6))},
    "healing-regions": {f"{case}-{group}" for case in
                        ("no-regions", "two-empty-regions", "unmarked-sheet", "sheet", "box", "void-interior", "wrong-exterior",
                         "wrong-head", "cylinder", "multi-void", "multi-solid", "nested-cavity", "nested-island",
                         "nested-disjoint", "nested-sheet", "nested-wrong-head")
                        for group in ("before", "after", "result")}
    | {f"sheet-repair-{case}-{group}" for case in ("open", "separated", "closed-box", "closed-cylinder", "disjoint-combined",
                                                 "disjoint-reversed", "disjoint-transverse", "disjoint-separate")
       for group in ("input", "attempts", "output", "disconnected")}
    | {f"sheet-repair-disjoint-{direction}-{group}" for direction in ("combined", "reversed", "transverse")
       for group in ("partial", "shell-cleanup")}
    | {f"disconnected-shells-{case}-{group}" for case in ("exterior-sheets", "exterior-three", "separate", "bounded-void", "cavity", "cavity-first")
       for group in ("before", "after", "layout")},
    "healing-seams": {f"{case}-{group}" for case in
                      ("planar", "crossed-cylinder", "crossed-hole", "crossed-v", "near-miss", "clear", "torus-both")
                      for group in ("before", "after", "position", "face-split", "post-faces", "split-points",
                                    "edge-split", "post-edges", "edge-split-points", "edge-split-anchors",
                                    "staged-face-split", "staged-final-flags", "staged-retained-vertices")}
    | {f"pole-{index}-{group}" for index in range(6) for group in ("crossing", "edge-split", "edge-split-points")},
    "stitch-closure-report": {case + group for group in ("", "-topology") for case in
                              ("offset", "exact", "partial", "squeeze", "cylinder", "hyperbola", "parabola", "ellipse", "conic-disc")}
    | {f"local-{stage}-{outcome}{group}" for stage in ("vertex", "edge", "split") for outcome in ("in", "out")
       for group in ("", "-topology")}
    | {f"common-{kind}{group}" for kind in ("short", "disabled", "long", "double", "manifold") for group in ("", "-topology")}
    | {f"radial-{order}{group}" for order in range(3) for group in ("", "-topology", "-pairs")}
    | {f"wr591-{variant}-{turn}" for variant in range(3) for turn in range(8)},
    "mesh-sizing": {"cylinder-chord", "cylinder-angle", "cylinder-floor", "flat-spline",
                    "bent-spline", "flat-spline-shared", "bent-spline-shared", "wire-extent",
                    "local-box-uniform", "local-box-sized", "local-box-region", "local-wire-line", "local-wire-arc"},
    "pole-reach": {"sliver-vertices", "sliver-chart", "sliver-sheet", "sliver-body", "sliver-body-face"},
    "rivet-sheet": {"rivet-sheet", "rivet-spec", "rivet-topology", "rivet-faces", "rivet-edge-samples"},
    "corner-normals": {"box-corner", "cylinder-rim", "sphere-south", "sphere-north", "cone-apex",
                       "pole-limit-2", "pole-limit-3", "pole-limit-4",
                       "signed-pole-partials", "signed-pole-uncertain", "signed-pole-zero",
                       "axis-tangent", "quadratic-cone", "translated-cone", "negative-cone",
                       "approximate-cone", "signed-normal", "signed-classification", "degree-five-classification",
                       "clipped-isocurve", "analytic-cone", "analytic-mirrored", "analytic-swapped",
                       "analytic-weight", "analytic-refusals", "analytic-line-reach", "analytic-periodic-profile",
                       "analytic-clipped-profile"},
    "mesh-refinement": {"saddle", "saddle-deviation", "inflection", "inflection-deviation", "cylinder", "torus",
                        "lattice-sheet", "lattice-sites", "skew-lattice-sheet", "skew-lattice-sites",
                        "box-shape", "box-shape-quality", "oblique-shape", "oblique-shape-quality",
                        "split-box", "split-box-quality", "oblique-refined", "oblique-refined-quality",
                        "cylinder-shape", "cylinder-shape-quality", "cylinder-shape-wall",
                        "sphere-poles", "sphere-poles-quality", "sphere-south-fan", "sphere-north-fan",
                        "cone-pole", "cone-pole-quality", "cone-tip-fan", "crossing-chords-sheet", "crossing-chords-arc",
                        "touching-chords-sheet", "touching-chords-anchor", "periodic-cut",
                        "retraced-sphere", "retraced-sphere-quality", "retraced-hemisphere", "retraced-hemisphere-quality",
                        "periodic-hole-base", "periodic-hole-base-quality", "periodic-hole-shifted", "periodic-hole-shifted-quality",
                        "thin-lens"},
    "curve-record": {
        f"{kind}-{sample}"
        for kind in ("line", "circle", "ellipse", "polyline", "spline", "rational")
        for sample in ("round-trip", *range(5))
    } | {"surface-intersection-round-trip"},
    "surface-record": {
        f"{kind}-{sample}"
        for kind in ("plane", "through-points", "cylinder", "cone", "sphere", "torus", "spline", "rational",
                     "revolution-angle-first", "revolution-profile-first")
        for sample in ("round-trip", *range(5))
    } | {"ball-patch-round-trip"},
    "surface-projection": {
        "outside-limit", "plane", "cylinder", "cone", "sphere-pole", "torus",
        *(f"revolution-{i}" for i in range(4)),
    },
    "curve-geometry": {
        f"{kind}-{index}"
        for kind, count in (("circle", 4), ("quarter-circle", 4), ("ellipse", 2), ("line", 1), ("intersection", 4))
        for index in range(count)
    } | {"nested-rejection"},
    "uv-record": {
        f"{kind}-{sample}" for kind in ("uv-spline", "uv-rational") for sample in ("round-trip", *range(5))
    } | {"frame", "plane"},
    "face-labels": {"limiting-cone", "zero-angle-cone", "spindle-torus", "horn-torus"},
    "planar-face": {f"{kind}-{sample}" for kind in ("axes", "points") for sample in (*range(3), "body", "mesh")},
    "edge-labels": {
        f"{kind}-{sample}" for kind in ("line", "circle", "ellipse") for sample in (*range(5), "mesh", "exchange", "invalid")
    } | {"line-wide-pcurve"},
    "lower-topology": {"structure", "mesh", "wire", "mixed-import-refused", "sheet-area", "invalid"},
    "radial-topology": {"radial", "sheet-export-refused", "box", "invalid", "backwards"},
    "shell-topology": {"closed-body", "closed-mesh", "void-body", "void-mesh", "invalid"},
    "periodic-edges": {f"{kind}-{index}" for kind in ("circle", "ellipse") for index in range(5)} | {"interval", "trim", "form"},
    "periodic-surfaces": {"closed-ring", "signed-ring", "closed-only-u", "signed-period", "outer-once",
                          "ends-apart", "weights-differ", "unclamped", "seam-projection", "periodic-pole",
                          "end-span-first", "end-span-higher", "forced-open", "forced-closed", "unclamped-end-span",
                          "near-bilinear", "near-pole", "near-weights", "near-spent-reach", "near-step", "near-periodic"},
    "polynomial-trim-bounds": {"strip-bounds", "corner-repair", "rational-pcurve", "refusals"},
    "rational-trim-bounds": {"extreme-weights", "vanishing-continued-weight"} |
        {f"corner-{i}-{part}" for i in range(2) for part in ("net", "repairs", "translated")},
    "conic-form": {"quarter", "tilted-ellipse", "off-plane", "wrong-radius", "wrong-interior", "reversed",
                   "backtracks-between-samples", "stationary-start", "stationary", "240-degrees", "400-degrees",
                   "uneven-full-turn"} | {f"quarter-grid-{i}-{row}" for i in range(4) for row in ("net", "geometry")},
    "analytic-curve-forms": {"line-net", "line-jets", "invalid"} | {
        f"{kind}-{i}-{row}" for kind in ("circle", "ellipse") for i in range(6) for row in ("net", "jets")
    },
    "analytic-surface-forms": {"invalid", "turns", "snap", "trims"} | {
        f"{kind}-{row}" for kind in ("cylinder", "cone", "sphere", "torus", "torus-own", "torus-own-whole",
                                     "cylinder-wound", "cone-wound", "spindle", "limiting-cone") for row in ("net", "jets")
    },
    "placed-revolution-forms": {"invalid", "snap", "profile-kinds"} | {
        f"{kind}-{row}" for kind in ("long-u", "long-v", "rational-u", "rational-v", "unclamped", "circle", "ellipse", "signed")
        for row in ("net", "jets")
    },
    "surface-chart-alignment": {"tube-counts", "snap", "axis-opposed", "tube", "axis-preference", "tube-end",
                                "common-frame", "common-grid", "common-trims", "revolution-frame"},
    "surface-boundary-extent": {"hole", "hemisphere", "bore-seam-first", "bore-hole-first", "dome", "extrema", "winding",
                                 "too-many-turns", "pole-row", "pole-row-exact", "torus", "cone", "thin"} | {
        *(f"both-poles-{i}" for i in range(6)), *(f"backtrack-{i}" for i in range(4)), *(f"lune-{i}" for i in range(24))
    },
    "pcurve-recovery": {"plane-line", "plane-polyline", "plane-cubic", "plane-rational", "rounded-end",
                        "cylinder-parallel", "cylinder-ruling", "cone-ruling", "sphere-meridian",
                        "torus-parallel", "torus-meridian", "spline-diagonal", "closed-rim", "closed-rim-reversed",
                        "off-plane", "oblique-cylinder", "plane-circle"},
    "pcurve-loops": {"spline-cylinder", "torus", "placed-torus", "authored-cubic", "authored-crossing",
                     "authored-overrun", "authored-rounded", "authored-rational", "authored-interval",
                     "affine-patch", "edge-reach", "face-reach"} | {
        *(f"cylinder-{i}" for i in range(4)), *(f"sphere-{i}" for i in range(4)), *(f"lune-{i}" for i in range(4)),
    },
    "wound-trims": {"short-strip", "long-strip", "clipped-strip-a", "clipped-strip-b", "shared-split"},
    "fitted-trims": {"inclined-cylinder", "patch-guide", "quarter-fit", "folded-left", "folded-right", "pole-incidence"},
    "folded-trims": {"cylinder-corner", "corner-jets", "cone-quarter-form", "cone-curve", "near-quarter", "off-support", "polynomial-ruling"},
    "trim-flux": {"linear", "rational-linear", "cubic", "periodic", "at-limit", "over-limit", "malformed",
                  "jet-quarter", "jet-unclamped", "jet-errors"},
    "step-exchange": {"simple", "headers", "short-names", "validation", "unicode", "units", "imperial",
                      "unit-conversion-chains", "unit-context-order",
                      "geometry-errors", "closed-spline-cylinder", "assembly-extract", "writer-reals", "writer-strings",
                      "writer-instances", "writer-file", "authored-direction", "authored-sharing", "authored-errors"} |
                     {f"authored-{kind}-{i}" for kind, ids in (
                         ("frame", (23, 24, 25, 47, 54)), ("axis", (46, 70)),
                         ("curve", (30, 31, 32, 33, 34, 55)), ("surface", (35, 36, 38, 39, 40, 56, 57, 58)),
                         ("pcurve", (63, 64, 67)),
                     ) for i in ids} | {f"frame-{i}" for i in (23, 24, 25, 47)} |
                     {f"{name}-{i}" for name in ("curve", "written-curve") for i in range(30, 35)} |
                     {f"{name}-{i}" for name in ("surface", "written-surface") for i in range(35, 40)},
    "step-splines": {"errors", "curve-26", "closed-rim", "authored-spline-sharing", "authored-polyline"} |
                    {f"authored-{kind}-{i}" for kind, ids in (
                         ("spline-curve", (20, 21, 22, 23, 24, 25, 76, 85, 87)),
                         ("spline-surface", (40, 41, 42, 43, 44, 45, 77)),
                         ("trim", (*range(30, 40), 69, 75, 86)), ("rectangle", (50, 51, 52)),
                         ("chart-trim", (83, 84)), ("chart-spline", (83, 84)),
                         ("reject", (60, 61, 62, 63, 64, 65, 66, 67, 68, 70, 71, 72, 73)),
                    ) for i in ids} |
                    {f"{key}-{i}" for key in ("curve", "curve-data") for i in range(20, 26)} |
                    {f"written-curve-{i}" for i in range(20, 27)} |
                    {f"{key}-{i}" for key in ("surface", "surface-data", "written-surface") for i in range(40, 46)} |
                    {f"{key}-{i}" for key in ("trim", "trim-data", "written-trim", "written-trim-data") for i in range(30, 40)} |
                    {f"{key}-{i}" for key in ("rectangle", "rectangle-data", "written-rectangle", "written-rectangle-data") for i in range(50, 53)},
    "step-pcurves": {"errors", "mapped-plane", "mapped-revolution", "mapped-errors",
                     "authored-association-errors", "authored-association-sharing"} |
                    {f"authored-associations-{i}" for i in (31, 58, 59, 60)} |
                    {f"authored-chart-line-{i}" for i in (26, 30, 45, 46, 47, 48, 50)} |
                    {f"{prefix}{key}" for prefix in ("", "written-") for key in
                     ("seam", "seam-1", "seam-2", "seam-spatial", "imperial", "imperial-spatial", "associations")} |
                    {f"{prefix}pcurve-{i}" for prefix in ("", "written-") for i in (45, 46, 47, 48, 50, 66, 69, 83, 123, 126)},
    "step-sweeps": {"errors", "rectangle", "authored-sweep-errors"} | {f"uv-{i}" for i in range(91, 95)} |
                   {f"authored-{kind}-{i}" for kind, ids in (
                       ("revolution", (10, 18, 97, 99)), ("extrusion", (13, 19, 21, 57)),
                       ("offset-surface", range(30, 40)), ("offset-curve", (41, 43, 44, 45, 55)),
                   ) for i in ids} |
                   {f"placed-{key}" for key in ("circle", "ellipse", "spline", "rational", "segment", "polyline", "errors")} |
                   {f"{key}-{i}" for key in ("surface", "written-surface") for i in (10, 13, 18, 19, 21, 30, 31, 32, 36, 37, 38, 39)} |
                   {f"{key}-{i}" for key in ("surface-data", "written-surface-data") for i in range(30, 40)} |
                   {f"{key}-{i}" for key in ("curve-data", "written-curve-data") for i in (41, 43, 44, 45)},
    "step-instances": {"errors", "pcurve", "rectangle", "edge-210", "edge-252", "edge-diagnostics",
                       "adaptive-arc-chord", "adaptive-arc-angle", "adaptive-inflection", "adaptive-cap"} |
                      {f"transform-{i}" for i in range(21, 25)} |
                      {f"{key}-{i}" for key in ("curve", "written-curve", "written-replica") for i in range(30, 36)} |
                      {f"written-trimmed-replica-{i}" for i in (40, 43)} |
                      {f"face-{i}{suffix}" for i in (233, 263, 324) for suffix in ("", "-mesh")} |
                      {f"{key}-{i}" for key in ("surface", "surface-data", "written-surface") for i in (50, 51, 52, 53, 54, 55, 58)},
    "step-spline-shell": {"shell", "shared-use-0", "shared-use-1", "mesh", "written-spline-sheet",
                          "twin-shell", "twin-shared-use-0", "twin-shared-use-1", "twin-mesh"},
    "step-spline-seam": {"shell", "seam-forward", "seam-reverse", "restarted-1", "restarted-3", "mesh"},
    "step-solid": {"closed-cylinder", "closed-cylinder-mesh", "closed-cylinder-circle-labels",
                   "flat-cone-apex-rejected", "flat-cone-boundary-rejected", "flat-cone-right-angle-rejected",
                   "flat-cone-angle-guard-rejected",
                   "backtracking", "backtracking-controls", "backtracking-mesh",
                   "backtracking-sheet", "backtracking-sheet-controls", "backtracking-sheet-mesh",
                   "twin-box", "twin-box-mesh", "twin-distinct", "twin-ambiguous", "folded-wall", "folded-wall-mesh",
                   "folded-wall-cap", "folded-wall-cap-mesh", "folded-wall-wide", "folded-wall-distinct"} |
                  {f"{key}{suffix}" for key in ("flat-cone", "flat-cone-negative", "flat-cone-limit", "flat-cone-offset")
                   for suffix in ("", "-mesh", "-height")},
    "step-assembly": {"assembly-products", "assembly-occurrences", "assembly-depth", "assembly-invalid-placements", "assembly-invalid-roots"},
    "step-analytic-faces": {f"{kind}-{case}" for kind in ("cylinder", "cone", "sphere", "torus") for case in (0, 1, 2, 3, "derived")},
    "step-singular-faces": {"sphere", "cone", "spline-pole", "horn-sector"},
    "step-exact-round": {"definition", "support-0", "support-1", "leader", "form", "jets", "exact-step", "bent-step", "closed-round"},
    "straight-rounds": {"planes", "skew-planes", "plane-cylinder-positive", "plane-cylinder-negative", "cylinders-positive", "cylinders-negative"},
    "high-order-rounds": {f"area-{order}" for order in range(2, 5)}
                       | {f"section-{order}-{weight}" for order in range(2, 5) for weight in ("negative", "positive")}
                       | {f"planar-{order}-{angle}-{weight}" for order in range(2, 5) for angle in ("square", "acute")
                          for weight in ("equal-area", "fixed")}
                       | {f"station-curved-{order}" for order in range(2, 5)}
                       | {"station-extended-4", "station-knot-left-3", "station-knot-right-3", "station-square-4",
                          "station-rational-cylinder-4"}
                       | {f"definition-{order}-{shape}-{weight}" for order in range(2, 5) for shape in ("graph", "cylinder")
                          for weight in ("equal-area", "fixed")}
                       | {"definition-3-knot-fixed"}
                       | {f"definition-1-{shape}-{mode}" for shape in ("graph", "cylinder")
                          for mode in ("constant", "law", "law-knot")}
                       | {f"definition-0-{shape}-{mode}" for shape in ("graph", "cylinder")
                          for mode in ("setbacks", "angle", "chord")}
                       | {f"chamfer-size-{mode}" for mode in ("setbacks", "angle", "chord", "refusals")}
                       | {"definition-0-knot-setbacks", "record-0-graph-angle", "record-1-graph-law-knot",
                          "record-1-cylinder-law", "record-4-cylinder-fixed", "face-chamfer", "face-chamfer-refusal",
                          "face-circular-round", "face-circular-round-refusal", "face-affine-radius", "face-affine-radius-refusal",
                          "face-quadratic-radius", "face-quadratic-radius-refusal", "face-multispan-radius",
                          "face-multispan-radius-refusal"}
                       | {f"record-{order}-graph-equal-area" for order in range(2, 5)}
                       | {f"face-high-order-{order}-{mode}{suffix}" for order in range(2, 5)
                          for mode in ("fixed", "equal-area") for suffix in ("", "-refusal")}
                       | {f"face-{family}-{side}{suffix}" for family in ("plane-cylinder", "cylinders")
                          for side in ("positive", "negative") for suffix in ("", "-refusal")}
                       | {f"face-{family}-{order}-{mode}{suffix}" for family in ("plane-cylinder", "cylinders")
                          for order in range(2, 5) for mode in ("fixed", "equal-area") for suffix in ("", "-refusal")}
                       | {f"face-{family}-chamfer-{side}{suffix}" for family in ("plane-cylinder", "cylinders")
                          for side in ("positive", "negative") for suffix in ("", "-refusal")}
                       | {f"face-{family}-radius-{mode}{suffix}" for family in ("plane-cylinder", "cylinders")
                          for mode in ("linear", "rational") for suffix in ("", "-refusal")}
                       | {f"face-spline-support-{mode}{suffix}" for mode in ("polynomial", "rational", "two-splines",
                                                                            "curved-leader", "radius-law", "curved-radius-law")
                          for suffix in ("", "-refusal")}
                       | {f"face-spline-support-{mode}-g{order}{suffix}"
                          for mode, order in (("polynomial", 2), ("two-splines", 3), ("curved-leader", 4))
                          for suffix in ("", "-refusal")},
    "offset-lifts": {"curved-partials", "arc-jump", "arc-narrow-jump", "crease-jump", "nonmonotone", "zero-offset"},
    "analytic-offset-lifts": {"cylinder", "cone", "sphere", "torus", "circle", "circular-arc",
                              "ellipse", "elliptical-arc", "parabola", "hyperbola", "uv-line", "spatial-line"},
    "swept-offset-lifts": {"extrusion", "revolution-profile-first", "revolution-angle-first", "revolution-wrapped"},
    "nested-offset-lifts": {"regular-kernel", "inverted-kernel", "collapsed-kernel", "regular-step", "inverted-step"},
    "extended-offset-lifts": {"clamped", "legacy-first", "legacy-second", "fixed-first", "fixed-second",
                              "fixed-inside", "fixed-reordered", "periodic-clamped", "periodic-extended"},
    "analytic-offset-extension": {"cylinder-before", "cylinder-close", "cylinder-wrap", "cylinder-after",
                                  "cylinder-small-open", "cylinder-small-closed", "cone-low", "cone-corner",
                                  "sphere-v", "sphere-corner", "torus-v", "torus-corner",
                                  "profile-circle-v", "profile-circle-corner"},
    "analytic-round-stations": {"cross-source-boundary", "wrap-closed-turn"},
    "rolling-ball-spines": {f"{key}{suffix}" for key in ("box", "convex-rim", "concave-rim", "elliptic-rim")
                            for suffix in ("", "-section-midpoints")} | {"elliptic-rim-closed-section-midpoints"},
    "bounded-round-spines": {"cylinder-sector", "cone-sector", "sphere-sector", "torus-sector"},
    "ring-insertion": {"cylinder", "frustum", "hollow-inner", "concave-boss", "sphere-shoulder", "torus-outer", "elliptic-rim"},
    "open-edge-rounds": {"acute-prism", "obtuse-prism", "tilted-prism", "concave-prism"},
    "face-bounds-without-edges": {"flat", "bulged", "positive-control-limit", "negative-control-limit", "vertex-limit"},
    "edge-sag-queries": {"trimmed-line", "line-endpoint", "full-circle", "trimmed-circle", "rational"},
    "face-point-contacts": {"two-ordered", "equal-distance", "hole", "near-hole-rim", "outside-spatial-radius",
                            "outside-outer-trim", "outside-all", "exact-interior"},
    "wound-face-point-contacts": {"before-seam", "after-seam", "just-outside-ruling", "outside-ruling", "past-axial-end", "outside-support"},
    "step-reference-validation": {"missing-product-context", "nested-and-repeated", "forward-and-self",
                                  "across-sections", "first-definition", "full-width-ids"},
    "step-mapped-topology": {"sheet", "vertex-loop", "missing-face", "missing-loop-edge", "missing-loop-vertex",
                              "missing-endpoint", "no-shells", "combined"},
    "translated-edge-sheet": {"trimmed-rational", "closed-circle", "parallel", "interior-tangent", "short-length", "above-threshold",
                              "below-body-tolerance"},
    "revolved-edge-and-vertex": {"cylinder-quarter", "negative-cone", "full-cylinder", "radial-sector", "radial-disk", "radial-annulus", "cone-tip",
                                 "axis-crossing", "axis-edge", "curved-contact", "trimmed-meridian", "closed-meridian", "vertex-quarter", "vertex-full-turn",
                                 "vertex-axis", "vertex-under-tolerance", "vertex-at-tolerance", "vertex-oblique"},
    "sweep-end-geometry": {"vertex-translate-at-limit", "vertex-translate-short", "vertex-translate-zero", "vertex-negative-rotation",
                           "vertex-stationary-rotation", "vertex-full-rotation", "edge-translate-at-limit", "edge-translate-short",
                           "edge-translate-rational", "edge-translate-signed", "edge-rotate-trimmed", "edge-rotate-crossing", "edge-rotate-axial",
                           "edge-rotate-full", "face-translate-at-limit", "face-translate-short", "face-negative-rotation", "face-full-rotation"},
    "cornered-sweep": {"square-right", "square-oblique", "circle-right", "scaled-right", "closed-square",
                       "square-bend", "circle-bend", "refuse-twist", "refuse-arc-at-corner", "refuse-scaled-arc",
                       "refuse-helix", "refuse-scaled-closed", "refuse-corner-at-closure"},
    "sweep-motion": {"linear-tie-x", "linear-tie-y", "linear-oblique", "linear-short", "linear-zero",
                     "rotation-oblique", "rotation-negative", "rotation-full", "rotation-near-full",
                     "rotation-on-axis", "rotation-scaled-axis-zone", "closure-open", "closure-closed",
                     "closure-slightly-short", "closure-slightly-long", "closure-over", "closure-zero",
                     "axis-crosses", "axis-boundary", "axis-outside", "axis-curved-sliver", "axis-tangent", "axis-transverse",
                     "axis-in-hole", "axis-through-hole-and-material"},
    "sweep-end-topology": {"translate-vertex", "translate-edge", "translate-face", "translate-adjacent", "rotate-edge", "rotate-hole",
                            "rotate-full-edge", "rotate-full-face", "rotate-fixed-vertex",
                            "budget-at-limit", "budget-over-limit", "budget-linear-over", "budget-linear-stationary",
                            "budget-rotation-over", "budget-rotation-full"},
    "sweep-cleanup": {"ordinary-face", "thin-face-small-zone", "thin-face-large-zone", "thin-face-split-edge",
                      "point-sized-face", "sphere-face", "detached-slit", "anchored-slit", "ordinary-hole"},
    "face-squeeze": {"isolated-thin", "isolated-split", "isolated-wide", "thin-box-base", "ordinary-box-base",
                     "regularized-selected", "two-short-arcs"},
    "coarse-mesh": {"coarse-tolerance", "coarse-preflight", "coarse-over", "coarse-exact", "coarse-sequence", "coarse-nonfinite"},
    "spline-trace-fit": {"parabolic", "rational"},
    "spline-point-placement": {"knot", "seam", "extension", "off-surface"},
    "spline-trace-runs": {"seam-between", "seam-at-sample", "knot", "closed-seam", "sharp-corner", "pole-between", "pole-at-end",
                          "pole-steep", "pole-near-miss", "cell-cross", "cell-rational", "cell-slab", "cell-folded"},
    "spline-trace-join": {"scrambled", "twins", "unfold", "closed-unfolded", "closed-joined", "junction", "neighboring-buckets",
                          "regular-graph", "regular-closed", "regular-empty", "regular-clipped", "regular-rational-seam"},
    "spline-implicit-field": {
        "field-plane", "field-cylinder", "field-sphere", "field-tangent", "field-cone", "field-torus", "field-apart", "field-zero",
        "sweep-interior", "sweep-two", "sweep-v", "sweep-low", "sweep-high", "sweep-high-next", "sweep-apart", "sweep-critical",
        "foot-plane", "foot-cylinder-axis", "foot-sphere-origin", "foot-sphere", "foot-cone", "foot-apex", "foot-torus",
        "roots-two", "roots-double", "roots-endpoints", "roots-clear", "roots-flat",
        "line-u", "line-v", "line-reverse", "line-collapsed", "divide-min-u", "divide-max-u", "divide-min-v", "divide-max-v",
        "critical-minimum", "critical-maximum", "critical-saddle", "critical-free", "critical-corner", "critical-degenerate",
        "topology-bowl-touch", "topology-corner-touch", "topology-loop", "topology-separated", "topology-saddle",
        "topology-repeated-edge", "topology-two-edges", "direction-plane", "direction-extended", "direction-parallel",
        "direction-rational", "direction-refine-near", "direction-refine-far",
        "pair-clipped-loop", "pair-clipped-loop-reversed", "pair-touch", "pair-saddle",
        "pair-cylinder", "pair-cylinder-clipped", "pair-sphere-pole", "pair-collapsed-branch", "pair-collapsed-touch",
        "coincident-rectangles", "coincident-identical", "coincident-reversed", "coincident-skew", "coincident-touch-edge",
        "coincident-separated", "coincident-rational-plane", "coincident-cylinder", "coincident-cylinder-periodic",
        "tangent-cubic-line", "tangent-cubic-skew", "tangent-quartic-skew", "tangent-quartic-transposed",
        "tangent-quartic-apart", "tangent-quartic-split",
        "valley-ruling", "valley-concave", "valley-curved", "valley-apart", "valley-split",
        "valley-partial-split", "valley-meeting", "valley-knot-ruling",
        "series-affine", "series-rational-source", "series-rational-target", "series-rational-both", "series-parallel",
        "local-field-affine", "local-field-rational-source", "local-field-rational-target", "local-field-rational-both",
        "local-field-parallel", "local-field-continued", "local-field-wide",
        "local-pair-touch", "local-pair-touch-swapped", "local-pair-touch-centered", "local-pair-separated",
        "local-pair-small-loop", "local-pair-shallow", "local-pair-curved-clip", "local-pair-saddle",
        "local-pair-saddle-centered", "local-pair-saddle-clipped", "local-pair-saddle-open",
        "local-pair-valley-ruling", "local-pair-valley-centered", "local-pair-valley-curved",
        "local-pair-valley-apart", "local-pair-valley-split", "local-pair-valley-meeting",
        "local-pair-valley-meeting-centered", "local-pair-valley-meeting-clip",
        "algebraic-plane", "algebraic-cylinder", "algebraic-sphere", "algebraic-torus",
        "algebraic-paraboloid", "algebraic-cubic", "algebraic-crease", "algebraic-constant",
        "quadric-sphere-tiny", "quadric-sphere-tilted-tiny", "quadric-sphere-touch", "quadric-sphere-near-touch",
        "quadric-sphere-apart", "quadric-sphere-bounded", "quadric-paraboloid-tiny", "quadric-paraboloid-touch",
        "quadric-paraboloid-apart", "quadric-paraboloid-stripe", "quadric-paraboloid-window", "quadric-tilted-ellipse",
        "algebraic-pair-loop", "algebraic-pair-clipped", "algebraic-pair-touch", "algebraic-pair-apart",
        "algebraic-pair-saddle", "algebraic-pair-identical-cubic", "algebraic-pair-coincident-cubic", "algebraic-pair-rational",
        "geom3-frame", "geom3-signed-insert", "geom3-signed-clamp", "geom3-clamped-surface-net",
        "geom3-clamped-surface-jet", "geom3-unclamped-bezier-cells", "geom3-false-outer-seam", "geom3-exposed-pole",
        "geom3-exposed-seam", "ssi-shape-plane", "ssi-shape-cylinder", "ssi-shape-cone", "ssi-shape-sphere",
        "ssi-shape-torus", "patch-set-open", "patch-set-open-swapped", "patch-set-circle", "patch-set-touch-dedup",
        "patch-set-tiny-loop", "patch-set-arc-dedup", "patch-set-empty", "patch-set-saddle",
        "patch-set-open-stats", "patch-set-open-swapped-stats", "patch-set-circle-stats", "patch-set-touch-dedup-stats",
        "patch-set-tiny-loop-stats", "patch-set-arc-dedup-stats", "patch-set-empty-stats", "patch-set-saddle-stats",
        "patch-search-regular", "patch-search-regular-stats", "patch-search-apart", "patch-search-apart-stats",
        "patch-search-budget", "patch-search-unresolved", "ssi-closest-bicubic", "ssi-closest-no-limit",
        "ssi-closest-zero-limit", "ssi-closest-short-limit", "ssi-closest-equal-limit", "ssi-closest-next-limit",
        "ssi-closest-long-limit", "ssi-closest-corner", "ssi-closest-radial-interior", "ssi-closest-radial-edge",
        "ssi-closest-period-axis", "ssi-closest-pole", "ssi-closest-point-chart"},
    "piecewise-merge": {
        f"{case}-{mode}-{kind}"
        for case in ("disjoint-sheets", "cross", "tee", "slit", "overlap", "same", "opposed", "touch",
                     "outside-box", "inside-box", "through-box", "boxes-disjoint", "boxes-overlap", "boxes-touch", "multi-cross",
                     "sphere-separated", "sphere-vertical-offset", "sphere-inside", "sphere-tangent", "cyl-vertical", "cyl-horizontal",
                     "cyl-between", "cyl-disjoint", "cyl-two", "disk-cross", "disk-overlap")
        for mode in ("material", "sheets") if case != "multi-cross" or mode == "material"
        for kind in ("result", "imprinted")
    } | {
        f"{case}-{mode}-{kind}{suffix}"
        for case in ("only-wire", "only-point", "cross-box", "wire-in-box", "wire-on-face", "point-in-box", "point-on-face",
                     "left-cross", "left-inside", "left-point", "wire-wire", "wire-overlap", "cross-sphere", "pure-pair",
                     "point-pair", "left-same-line", "circle-cross-line", "circle-tangent", "circle-skew", "two-circles",
                     "same-circles", "circle-arc", "arc-arc", "ellipse-line", "circle-closed-transfer",
                     "parabola-cross-line", "parabola-skew", "parabola-overlap", "hyperbola-cross-line",
                     "hyperbola-overlap", "parabola-hyperbola")
        for mode in ("material", "sheets")
        for kind in ("result", "imprinted")
        for suffix in ("", "-lower")
    } | {
        f"piecewise-sweep-{case}"
        for case in ("whole-box", "whole-sheet", "whole-wire", "whole-point", "selected-edge", "selected-point",
                     "selected-sheet", "selected-box-face", "revolve-edge", "revolve-point", "revolve-sheet",
                     "whole-cylinder-axis", "whole-cylinder-side", "whole-sphere-axis")
    },
    "whole-body-sweep": {f"{case}-{kind}" for case in
                         ("box-axis", "box-negative", "box-diagonal", "box-grazing", "cylinder-axis", "sphere-axis",
                          "cylinder-negative", "sphere-negative", "cylinder-oblique", "cylinder-side",
                          "cylinder-axis-short", "cylinder-axis-tall",
                          "sphere-oblique", "sphere-side", "bowl-sheet", "bowl-holed", "bowl-remapped")
                         for kind in ("silhouettes", "result", "record")} |
                        {f"{case}-{kind}" for case in
                         ("free-edge", "parallel-edge", "isolated-point", "mixed-box-wire", "planar-sheet",
                          "intersect-contact", "intersect-partial", "intersect-inside", "intersect-through",
                          "intersect-attached", "intersect-rail-through", "intersect-rail-inside",
                          "intersect-rail-boundary", "intersect-box-through",
                          "intersect-rail-sphere-pole", "intersect-rail-sphere-off-axis",
                          "merge-sphere-offset", "merge-sphere-seam", "merge-sphere-cap",
                          "merge-sphere-outside", "merge-cylinder-sheet", "merge-coincident-sphere",
                          "merge-coincident-sphere-negative", "merge-coincident-cylinder", "merge-coincident-cylinder-extension",
                          "merge-partial-sphere-circle", "merge-partial-sphere-arc", "merge-partial-sphere-negative",
                          "merge-partial-sphere-forward-refusal", "merge-coincident-sphere-arc", "merge-touch-sphere-arc")
                         for kind in ("result", "record")} | {"intersect-box-through-boundary"},
    "curved-end-round": {"cylinder-end", "two-cylinder-ends"},
    "tangent-end-round": {"front-rib", "front-measures", "concave-front-rib", "concave-back-rib", "concave-measures"},
    "tangent-end-chamfer": {"front-rib", "front-measures", "concave-front-rib", "concave-back-rib", "concave-measures"},
    "drafted-tangent-round": {"drafted-rib", "drafted-measures"},
    "mixed-corner": {f"patch-{i}-{kind}" for i in range(2)
                     for kind in ("samples", "shared-ends", "form", "definition", "rebuild", "topology")} | {"alignment-unit-guide"} |
    {f"alignment-{stage}-{kind}" for stage in ("input", "output") for kind in ("guide", "uv", "field")} |
    {f"round-{i}-{kind}" for i in range(2) for kind in ("net", "trim", "corner-tolerance", "homogeneous-jets", "unit-image")} | {
        f"patch-{i}-{kind}-{j}" for i in range(2) for kind in ("side", "field", "direction", "tangent", "frame") for j in range(4)
    } | {f"{prefix}-settings" for prefix in ("ring", "drafted-ring", "small-ring", "wide-ring")} |
    {f"{prefix}-edge-{name}" for prefix in ("ring", "drafted-ring", "small-ring", "wide-ring") for name in ("convex", "concave", "seam", "beyond")} |
    {f"{prefix}-face-{name}" for prefix in ("ring", "drafted-ring", "small-ring", "wide-ring") for name in ("common", "convex-wall", "concave-wall")} |
    {f"{prefix}-round-{i}-{kind}" for prefix in ("drafted", "small", "wide") for i in range(2) for kind in ("net", "corner-tolerance")} |
    {f"{prefix}-patch-{i}-topology" for prefix in ("drafted", "small", "wide") for i in range(2)} |
    {f"{prefix}patch-{i}-{kind}" for prefix in ("", "drafted-", "small-", "wide-") for i in range(2)
     for kind in ("round-topology", "rib", "area")} | {f"{prefix}mixed-body" for prefix in ("", "drafted-", "small-", "wide-")} |
    {f"{prefix}-body" for prefix in ("chamfer", "unequal-chamfer", "drafted-chamfer")} |
    {f"{prefix}-{i}-{kind}" for prefix in ("chamfer", "unequal-chamfer", "drafted-chamfer") for i in range(2)
     for kind in ("definition", "form", "support", "trim", "topology", "round-topology", "rib", "area")} |
    {f"{prefix}-{i}-side-{j}" for prefix in ("chamfer", "unequal-chamfer", "drafted-chamfer") for i in range(2) for j in range(4)},
    "spline-round-knot-crossing": {f"face-spline-support-{mode}-g2{suffix}"
                                  for mode in ("smooth-knot", "split-knot", "jump-knot") for suffix in ("", "-crossing", "-refusal")}
                                 | {"face-spline-support-jump-knot-g2-limits"}
                                 | {f"face-spline-support-jump-knot-g3{suffix}" for suffix in ("", "-crossing", "-refusal", "-limits")}
                                 | {f"face-spline-support-c1-knot-g{order}{suffix}" for order in (2, 3)
                                    for suffix in ("", "-crossing", "-refusal", "-limits", "-bound")},
    "equal-area-spline-rounds": {f"face-spline-support-{mode}-g{order}-equal-area{suffix}"
                                 for mode, order in (("polynomial", 2), ("curved-leader", 3), ("two-splines", 4))
                                 for suffix in ("", "-weights", "-refusal")},
    "circular-rounds": {"rim", "local-spindle", "cone-plane", "sphere-plane-reversed", "sphere-sphere", "sphere-cylinder-upper",
                        "sphere-cylinder-lower", "torus-plane-inner", "torus-plane-outer",
                        "torus-plane-inward-inner", "torus-plane-inward-outer", "torus-torus"},
    "point-rounds": {"torus-plane", "cylinder-cylinder"},
    "ball-corners": {"pyramid-0", "pyramid-1", "wide-0", "wide-1", "wide-2", "sphere-0", "cylinder-0", "cone-0",
                     "one-plane-0", "three-spheres-0"},
    "rounded-boxes": {"regular", "regular-mesh", "regular-samples", "shallow", "shallow-mesh", "shallow-samples"},
    "selected-box-rounds": {f"{name}{suffix}" for name in ("single", "adjacent", "opposite", "four", "wide")
                            for suffix in ("", "-mesh", "-samples")},
    "mixed-box-rounds": {f"{name}{suffix}" for name in ("turn", "tripod", "zigzag", "collar", "two-balls", "opposite-mitres")
                         for suffix in ("", "-mesh", "-samples")},
    "per-edge-box-rounds": {f"{name}{suffix}" for name in ("parallel", "parallel-wide", "isolated", "turn-and-rail", "ball-and-turn", "two-balls")
                            for suffix in ("", "-mesh", "-samples")},
    "linear-radius-rounds": {f"{name}{suffix}" for name in ("increasing", "decreasing")
                              for suffix in ("", "-mesh", "-samples", "-vertices")},
    "cubic-radius-rounds": {f"{name}{suffix}" for name in
                             ("wr646", "reverse", "nonuniform", "equal-ends", "sloped", "sloped-spline",
                              "cubic-rational", "quartic-rational")
                             for suffix in ("", "-mesh", "-samples", "-vertices")},
    "radius-law-corners": {"sphere-zone"} | {f"{name}{suffix}" for name in
                                             ("dip", "quadratic-dip", "mixed", "peak", "nonaffine-dip", "nonaffine-peak",
                                              "rational-dip", "rational-peak")
                                             for suffix in ("", "-mesh", "-samples", "-corners")},
    "variable-edge-junctions": {f"{name}{suffix}" for name in ("wr300-two", "wr300-four", "slanted", "slanted-asymmetric")
                                                      for suffix in ("", "-vertices", "-mesh", "-samples")}
                               | {f"{name}-source{suffix}" for name in ("slanted", "slanted-asymmetric")
                                                          for suffix in ("", "-mesh", "-samples")}
                               | {f"{name}{suffix}" for name in ("skew-two", "skew-four", "triangle", "pentagon")
                                                    for suffix in ("", "-vertices", "-mesh", "-orientations",
                                                                   "-source", "-source-vertices", "-source-mesh")}
                               | {f"zero-{name}{suffix}" for name in ("forward", "reverse", "all-forward", "all-reverse")
                                                         for suffix in ("", "-vertices", "-mesh")}
                               | {f"retry-{name}{suffix}" for name in ("source", "forward", "larger-start", "turned", "small", "small-2")
                                                          for suffix in ("", "-vertices", "-mesh")},
    "spline-taper": {f"wedge-{name}{suffix}" for name in ("default", "all", "rational")
                     for suffix in ("", "-vertices", "-mesh", "-source", "-source-vertices", "-source-mesh")}
                    | {f"double-tip-{name}{suffix}" for name in ("cubic", "rational", "peak", "quadratic-peak")
                       for suffix in ("", "-vertices", "-mesh")},
    "fillet-removal": {f"removal-{mode}{suffix}" for mode in ("default", "exact")
                       for suffix in ("", "-vertices", "-mesh", "-not-exact",
                                      "-source", "-source-vertices", "-source-mesh")},
    "surface-distance-bounds": {"clipped-plane", "far-rational-sheet", "multi-span", "cylinder-cap",
                                 "box-normal", "box-outside-edge", "sphere-axis", "sphere-oblique",
                                 "annular-cap-hole", "annular-cap-material", "far-affine-plane", "definition-slack",
                                 "radial-cylinder", "radial-cone", "radial-sphere", "radial-torus",
                                 "swept-extrusion", "swept-revolution", "swept-revolution-swapped", "wrapped-spline",
                                 "ball-patch-outward", "ball-patch-inward", "ball-patch-clipped",
                                 "ball-patch-transform", "ball-patch-refusals", "ball-patch-near-collapse",
                                 "ball-boundary-near", "ball-boundary-far", "ball-boundary-adoption"},
    "composite-trim-ranges": {"wr34-crossed-join", "trimmed-rectangle"},
    "body-contact": {"face-touch", "small-gap-yes", "small-gap-no", "small-gap-distance", "face-overlap",
                     "edge-face", "interpenetrating", "far-boxes", "far-boxes-distance", "containment",
                     "containment-swapped", "containment-distance", "spheres-separated", "spheres-within-tolerance",
                     "spheres-distance", "spheres-crossing", "cylinder-piercing", "cylinder-tangent",
                     "cylinder-gap-no", "cylinder-gap-yes", "cylinder-gap-distance", "peg-clearance", "peg-distance",
                     "disk-rim-touch", "disk-rim-oblique", "disk-rim-gap", "disk-rim-distance", "ops-batch", "ops-single",
                     "ops-gap", "ops-gap-reversed", "ops-gap-contained", "ops-batch-undecided", "ops-distance-undecided", "ops-invalid"},
    "portable-stitch": {"gather", "gather-open", "pair", "pair-open", "over-gap", "over-gap-open", "cap", "cap-open",
                        "lid", "lid-open", "fin", "fin-open", "interior", "sphere-open", "invalid", "partition-cap", "partition-cap-open",
                        "neighbor-cap", "neighbor-cap-open"},
    "face-merge": {"plain", "imprinted", "removed", "kept", "single-kept", "union", "disjoint", "invalid",
                   "cylinder-imprinted", "cylinder-merged", "cylinder-kept"},
    "angular-face-merge": {f"{shape}-{case}" for shape in ("cylinder-sector", "cylinder-turn", "cone-turn",
                           "cylinder-interior", "cone-interior", "rotated-cylinder-interior", "rotated-cone-interior",
                           "rotated-cylinder-turn", "distinct-cylinders")
                           for case in ("sewn", "merged", "preserved")} | {"rotated-cylinder-turn-seam"},
    "thread-root-merge": {"cut", "merged", "kept-crossings", "root-seams", "root-seam-endpoints", "record-export"},
    "portable-validation": {"box", "cylinder", "vertex-gap", "unowned-vertex", "record-preflight"},
    "record-agreement": {"box", "cylinder", "edge-start", "edge-end", "vertex-limit",
        "trim-start", "trim-middle", "trim-end", "clockwise", "two-outers", "point-loop", "period-jump", "empty"},
    "degenerate-span-repair": {"clean", "ops", "repair", "movement", "partial", "endpoint", "support", "weighted", "varying-weights"},
    "short-edge-contraction": {"single", "batch", "below", "above", "long"},
    "two-edge-sliver": {"coincident", "bow-keep", "bow-drop", "larger-keep", "larger-drop"},
    "wire-edge-contraction": {"head-middle", "head-end", "nonhead-end", "single", "cluster", "parallel", "wire-trim-error"},
    "cash-karp-quadrature": {"blind-embedded", "scalar", "short-and-errors", "rate-forward", "rate-reverse",
        "rate-partitioned", "rounding-payable", "rounding-refused", "invalid-budget-controls", "last-node-forward",
        "last-node-reverse"},
    "span-speed": {"polynomial", "rational", "translated-rational", "knot-left", "knot-right", "constant-rational",
        "arc-polynomial", "arc-short", "arc-unresolved", "arc-multispan", "arc-multispan-left",
        "arc-multispan-right", "arc-linear-rational"},
    "line-queries": {"project-interior", "project-before", "project-after", "project-on-line", "cross", "touch",
        "overlap", "within", "at-tolerance", "apart", "skew-apart", "invert-interior", "invert-endpoint",
        "invert-scaled-close", "invert-away", "invert-outside", "step-farthest", "step-farthest-tie", "step-normal-outside",
        "step-intersect-close", "step-intersect-away"},
    "curve-path-proofs": {"parabola-bounds", "rational-bounds", "corner-bounds", "corner-left-bounds", "reverse",
        "reparameterized", "bowed", "corner", "rational"},
    "endpoint-contacts": {"first-endpoint", "second-endpoint", "endpoint-outside-tolerance"},
    "offset-curve-knots": {"forward", "trimmed", "reversed", "reversed-filter", "jet-forward", "jet-reversed"},
    "curve-contact-proofs": {"crossing", "crossing-reversed", "coincident", "flat", "bent", "rational-bent",
        "two-crossings", "two-meetings-within-zero", "subdivided-crossing", "subdivided-apart", "conic-single", "conic-double"},
    "projected-curve": {"parallel", "rotation", "perspective", "conic-single", "conic-double", "conic-edge-on",
        "edit-knots", "edit-continuity", "edit-domain", "edit-reflected", "edit-reversed", "edit-trimmed", "rigid-nested"}
        | {f"{edit}-{kind}" for edit in ("rigid", "scaled") for kind in ("parallel", "rotation", "perspective")},
    "spline-trim": {"snap-lower-bound", "snap-upper-bound", "snap-tight-knot", "snap-retain-short-domain", "snap-covered",
        "pole-from-left-keep-head", "pole-from-left-keep-tail", "pole-from-right-keep-head", "pole-from-right-keep-tail",
        "keep-rational-head", "keep-rational-tail", "pole-to-nearer-knot", "pole-after-short-span", "pole-on-tiny-curve",
        "outside-below", "outside-above", "collapsed", "polynomial-head", "polynomial-tail", "polynomial-tight-zone",
        "uv-default", "uv-preserved-head", "uv-preserved-tail", "uv-preserved-pole",
        "remove-head", "remove-tail", "remove-interior", "remove-multiple"},
    "legacy-curve": {"placed-rotation"} | {p + n for p in ("", "data-") for n in (
        "parallel-v32-ascii", "perspective-v34-le", "perspective-v36-ascii", "rotation-v36-be", "nested-unknown",
        "spline-poly-v32-ascii", "spline-rational-v36-le", "spline-signed-v36-be", "spline-3d-as-2d",
        "hermite-stored-basis", "projected-offset-be", "composite-ascii", "nested-limit", "nested-excessive",
        "truncated", "oversized", "unsupported")},
    "legacy-surface": {prefix + name for prefix in ("", "data-") for name in (
        "polynomial-ascii-v32", "positive-rational-le-v36", "unclamped-rational-be-v36", "signed-zero-be-v36",
        "plane-ascii-v36", "plane-cached-domain-be", "curve-on-surface-ascii", "iso-surface-be",
        "extrusion-ascii-v32", "extrusion-swapped-be-v36", "bounded-mixed-ascii", "bounded-nested-le",
        "bounded-oversized-be", "power-polynomial-ascii", "power-rational-le", "power-degree-split-be",
        "step-extrusion-swapped-ascii", "step-bounded-extrusion-le", "step-plane-cached-be", "step-elliptic-extrusion-be",
        "offset-curved-ascii", "offset-extension-clamp-be", "offset-wrap-le", "offset-ruled-extension-le",
        "offset-nested-cancel-be", "offset-power-be", "offset-zero-break-be", "offset-positive-break-be",
        "offset-extension-truncated-le",
        "surface-truncated", "surface-oversized", "surface-unsupported",
        "revolution-swapped-ascii", "step-revolution-swapped-ascii", "revolution-no-polar-be",
        "cylinder-inside-out-le", "step-cylinder-inside-out-le",
        "cone-axial-be", "step-cone-axial-be", "cone-unbounded-be", "step-cone-unbounded-be",
        "sphere-inside-out-be", "step-sphere-inside-out-be", "sphere-poles-le", "step-sphere-poles-le",
        "torus-swapped-le-v32", "step-torus-swapped-le-v32")} | {
        prefix + name for prefix in ("map-", "jet-") for name in (
            "revolution-swapped-ascii", "revolution-no-polar-be", "cylinder-inside-out-le", "cone-axial-be",
            "cone-unbounded-be", "sphere-inside-out-be", "sphere-poles-le", "torus-swapped-le-v32")},
    "legacy-conic": {prefix + name for prefix in ("", "data-") for name in (
        "circle-ascii-v36", "ellipse-reversed-le-v36", "ellipse-projected-be-v36",
        "ellipse-planar-ascii-v36", "hyperbola-be-v36", "parabola-ascii-v32")},
    "tolerance-defect-repair": {"hair", "gap", "cap", "cap-gap", "low", "clean", "cut", "refused-cut", "combined"},
    "curved-measure-closure": {"cylinder", "rim-gap", "affine-corner-gap", "non-affine", "non-affine-corner-gap",
        "non-affine-outside", "rational-outside", "rational-positive-denominator"},
    "surface-sections": {"tilted", "horizontal", "quadrant", "twice", "away",
                         "tilted-0", "horizontal-0", "quadrant-0", "twice-0", "twice-1", "away-0",
                         "aligned", "shifted", "off-axis", "window", "aligned-0", "shifted-0", "shifted-1",
                         "off-axis-0", "off-axis-1", "off-axis-2", "window-0", "window-1",
                         "cylinder", "cylinder-0", "cylinder-1", "frustum", "frustum-0", "frustum-1",
                         "frustum-upper", "frustum-upper-0", "apex", "apex-0", "apex-1"}
                        | {f"cylinder-plane-{case}{suffix}" for case, count in (
                               ("transverse", 1), ("oblique", 1), ("height-clip", 2),
                               ("parallel", 2), ("tangent", 1), ("disjoint", 0))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"cone-plane-{case}{suffix}" for case, count in (
                               ("transverse", 1), ("oblique", 1), ("oblique-clip", 2), ("axial", 2),
                               ("tangent", 1), ("parabolic", 2), ("hyperbolic", 2), ("disjoint", 0))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"torus-plane-{case}{suffix}" for case, count in (
                               ("horizontal", 2), ("equator", 2), ("top", 1), ("axis", 2), ("window", 2),
                               ("away", 0), ("horn", 2), ("spindle", 2), ("oblique", 4),
                               ("offset-axial", 2), ("steep", 2), ("oblique-window", 6),
                               ("villarceau", 8), ("polar-window", 2))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"spline-plane-{case}{suffix}" for case, count in (
                               ("saddle", 2), ("interior-loop", 1), ("clipped-loop", 1),
                               ("tangent", 1), ("rational", 1), ("overlap", 4), ("wr75-quartic", 1))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"plane-plane-{case}{suffix}" for case, count in (
                               ("orthogonal", 1), ("oblique", 1), ("outside-window", 0),
                               ("endpoint", 0), ("parallel", 0), ("coincident-overlap", 4),
                               ("coincident-disjoint", 0), ("coincident-edge", 5), ("coincident-corner", 5))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {"plane-plane-endpoint-witness"}
                        | {f"radial-pairs-{case}{suffix}" for case, count in (
                               ("crossing", 2), ("reversed", 2), ("tangent", 1), ("internal-tangent", 1),
                               ("contained", 0), ("separate", 0), ("end-contacts", 2),
                               ("angular-window", 1), ("coaxial-overlap", 1), ("coaxial-frustum", 1))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"crossing-cylinders-{case}{suffix}" for case, count in (
                               ("orthogonal", 4), ("oblique", 4), ("reversed", 4), ("height-window", 10),
                               ("angular-window", 1), ("separated-windows", 0))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"general-cylinders-{case}{suffix}" for case, count in (
                               ("unequal-orthogonal", 2), ("unequal-oblique", 4), ("skew-equal", 2),
                               ("skew-unequal", 1), ("skew-separate", 0), ("skew-contact", 1),
                               ("unequal-window", 1))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"off-axis-{case}{suffix}" for case, count in (
                               ("two-loops", 2), ("one-loop", 2), ("external-contact", 1), ("external-gap", 0),
                               ("inside-gap", 0), ("clipped-window", 1), ("growing-cone", 2),
                               ("narrowing-cone", 2), ("common-apex", 2))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"cone-pair-{case}{suffix}" for case, count in (
                               ("parallel-cylinder-cone", 3), ("parallel-opposed-cones", 2),
                               ("parallel-trim-window", 0), ("parallel-contained", 0),
                               ("skew-cylinder-cone", 2), ("skew-two-cones", 2),
                               ("apex-generators", 2), ("apex-only", 1))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"sphere-torus-{case}{suffix}" for case, count in (
                               ("central-two-rings", 2), ("axial-two-rings", 2), ("coaxial-gap", 0),
                               ("outer-tangent-ring", 1), ("offset-tube-loop", 2), ("offset-larger-loop", 4),
                               ("offset-trimmed-window", 1), ("spindle-inner-rings", 4))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"torus-radial-{case}{suffix}" for case, count in (
                               ("coaxial-cylinder", 4), ("coaxial-tangent", 4), ("coaxial-gap", 0), ("coaxial-cone", 4),
                               ("parallel-offset-cylinder", 6), ("parallel-trimmed-cylinder", 2),
                               ("skew-cylinder", 6), ("skew-cone", 4), ("spindle-coaxial-cylinder", 4))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"coaxial-tori-{case}{suffix}" for case, count in (
                               ("transverse", 4), ("external-tangent", 2), ("gap", 0), ("unequal", 4),
                               ("contained", 0), ("clipped", 2), ("ring-spindle-gap", 0))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"parallel-tori-{case}{suffix}" for case, count in (("offset", 18), ("offset-height", 8))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"centered-tori-{case}{suffix}" for case, count in (("orthogonal", 9), ("tilted", 10), ("clipped", 1))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"spatial-tori-{case}{suffix}" for case, count in (
                               ("centered-unequal", 6), ("skew", 4), ("gap", 0),
                               ("skew-clipped", 1), ("centered-unequal-clipped", 1))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"spline-pair-{case}{suffix}" for case, count in (
                               ("crossing", 1), ("clipped-crossing", 1), ("closed-loop", 1), ("clipped-loop", 2),
                               ("isolated-tangent", 1), ("tangent-line", 1), ("saddle-vertex", 4), ("separated", 0),
                               ("reversed-overlap", 10), ("rational-crossed-cylinders", 1),
                               ("projective-tangent-point", 1), ("projective-tangent-line", 1),
                               ("projective-overlap", 10), ("projective-saddle", 4),
                               ("warped-tangent-point", 1), ("warped-tangent-line", 1),
                               ("warped-clipped-overlap", 8), ("warped-saddle", 4),
                               ("product-tangent-point", 1), ("product-tangent-line", 1),
                               ("wr75-steinmetz", 8), ("wr75-steinmetz-swapped", 8),
                               ("parallel-external", 1), ("parallel-external-swapped", 1),
                               ("parallel-internal", 1), ("parallel-internal-swapped", 1),
                               ("parallel-band", 3), ("parallel-band-swapped", 3),
                               ("parallel-band-touch", 1), ("parallel-band-touch-swapped", 1),
                               ("sphere-in-cylinder", 1), ("sphere-in-cylinder-swapped", 1),
                               ("torus-plane-circle", 1), ("torus-plane-circle-swapped", 1))
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"spline-pair-{case}{order}{suffix}" for case, count in (
                               ("cylinder-plane-line", 1), ("parabolic-cylinder-plane-line", 1),
                               ("cubic-plane-line", 1), ("quartic-ridge-plane-line", 1),
                               ("quartic-plane-circle", 1),
                               ("sphere-plane-point", 1), ("paraboloid-plane-point", 1),
                               ("saddle-plane-node", 4), ("parabolic-cylinders-crossing-node", 4))
                           for order in ("", "-swapped")
                           for suffix in ("", *(f"-{i}" for i in range(count)))}
                        | {f"tiny-{pair}-{radius}" for pair in ("spheres", "plane")
                           for radius in ("1e-3", "1e-4", "1e-5", "1e-7")},
    "ring-removal": {f"{model}{suffix}" for model in
                     ("boss", "boss-copy", "sphere", "torus", "elliptic-boss", "inclined-elliptic-boss", "spline-boss")
                     for suffix in ("", "-vertices", "-mesh", "-source", "-source-vertices", "-source-mesh")},
    "step-voids": {"one", "one-mesh", "two", "two-mesh", "model-mixed", "model-open", "model-closed", "model-incidence", "layout-refusals",
                   "part-root", "part-representations", "part-face-counts", "part-refusals"} |
                  {f"written-{key}" for key in ("plain", "one", "two", "hole", "vertex-loop")} |
                  {f"export-model-{key}" for key in ("box", "one", "two", "sheet", "cylinder", "cylinder-seams", "cylinder-chart", "surface-trace",
                                                        "sweep-revolution", "sweep-extrusion")} |
                  {f"faceted-output-{key}" for key in ("cube", "near", "gap", "missing-face", "open-flag", "split", "collapsed", "hole", "brep", "triangles")},
    "step-faceted": {"explicit", "explicit-mesh", "implicit", "implicit-mesh", "hole", "hole-mesh", "errors",
                     "slits-explicit", "slits-explicit-mesh", "slits-inferred", "slits-inferred-mesh",
                     "slits-vertex", "slits-vertex-mesh", "slits-spline", "slits-spline-mesh", "protected-vertices",
                     "reversed-corner-bound", "reversed-corner-face",
                     "excessive-conic-gap", "offset-collapse", "offset-plane", "extruded-parallel", "extruded-coplanar",
                     "extruded-hyperbola-unmatched", "extruded-reversed-trim-offset", "revolved-ellipse-band-refusal",
                     "polyline-errors", "spline-circle-loop-errors"} | {
        f"{case}{suffix}" for case in ("same-sense-hole", "marked-hole", "clockwise-outer", "spline-hole-sense")
        for suffix in ("", "-mesh", "-loops")
    } | {
        f"{case}{suffix}" for case in ("tangent-bore", "two-contacts", "contact-chain")
        for suffix in ("", "-mesh", "-contacts")
    } | {
        f"{case}{suffix}" for case in ("twin-rims", "twin-spline", "tolerant-corner")
        for suffix in ("", "-mesh")
    } | {
        f"{case}{suffix}" for case in ("repaired-line", "tolerant-lines", "tolerant-circle")
        for suffix in ("", "-mesh", "-reach")
    } | {
        f"{case}{suffix}" for case in ("extrusion-up", "extrusion-down", "extrusion-nurbs", "extrusion-offset")
        for suffix in ("", "-mesh", "-support")
    } | {
        f"{case}{suffix}" for case in ("parabola-edge", "hyperbola-edge")
        for suffix in ("", "-mesh", "-samples")
    } | {
        f"{case}{suffix}" for case in ("extruded-line", "extruded-spline", "extruded-half-ellipse",
                                      "extruded-full-ellipse", "extruded-parabola", "extruded-hyperbola",
                                      "extruded-oblique-ellipse", "extruded-polyline")
        for suffix in ("", "-mesh", "-domain")
    } | {
        f"revolved-frustum-{axis}-{seam}{suffix}" for axis in ("up", "down") for seam in ("seam", "band")
        for suffix in ("", "-mesh", "-profile")
    } | {
        f"revolved-{profile}{suffix}" for profile in ("ellipse", "parabola", "quadratic", "hyperbola", "ellipse-poles")
        for suffix in ("", "-mesh", "-profile")
    } | {
        f"polyline-{case}{suffix}" for case in ("across", "across-reverse", "at-seam", "restarted", "loop-of-open", "open-tolerant")
        for suffix in ("", "-mesh", "-span")
    } | {
        f"spline-circle-{case}{suffix}" for case in ("disk", "quarter", "sense-fallback", "authored-uv", "unrolled")
        for suffix in ("", "-mesh", "-edge")
    },
    "step-poles": {"sphere", "sphere-mesh", "one-pole", "one-pole-mesh", "cone", "cone-mesh", "rounded", "rounded-mesh",
                   "hemisphere", "hemisphere-mesh", "rotated", "rotated-mesh", "no-pole", "no-pole-mesh",
                   "dome-through-poles", "dome-through-poles-mesh", "equatorial-dome", "equatorial-dome-mesh",
                   "oblique-dome-pcurve-error", "authored-meridian", "authored-meridian-mesh",
                   "reversed-meridian", "reversed-meridian-mesh", "invalid",
                   "spline-pole", "spline-pole-controls", "spline-pole-mesh",
                   "rational-spline-pole", "rational-spline-pole-controls", "rational-spline-pole-mesh",
                   "sphere-complement", "sphere-complement-mesh", "sphere-complement-areas",
                   "sphere-complement-wrap", "sphere-complement-wrap-mesh", "sphere-complement-wrap-areas",
                   "sphere-complement-reversed", "sphere-complement-reversed-mesh", "sphere-complement-reversed-areas",
                   "meridian-slit", "meridian-slit-mesh", "reseated-slit", "reseated-slit-mesh", "off-meridian-slit",
                   "revolved-polar-slit", "revolved-polar-slit-mesh", "spline-polar-slit", "spline-polar-slit-mesh",
                   "off-spline-seam-slit", "off-revolution-seam-slit"} | {
        f"{case}{suffix}" for case in ("offset-sphere", "offset-cone")
        for suffix in ("", "-mesh", "-radius")
    } | {
        f"{case}{suffix}" for case in ("revolved-sphere", "revolved-cone-cap", "revolved-sphere-cap")
        for suffix in ("", "-mesh", "-profile")
    },
    "step-bands": {"tube", "tube-mesh", "caps-first", "caps-first-mesh", "sheet", "sheet-mesh", "aligned", "aligned-mesh",
                   "cone", "cone-mesh", "sphere", "sphere-mesh", "elbow", "elbow-mesh", "split-elbow", "split-elbow-mesh",
                   "torus-outer", "torus-outer-mesh", "torus-inner", "torus-inner-mesh", "spline-v", "spline-v-mesh",
                   "spline-u", "spline-u-mesh", "spline-u-split", "spline-u-split-mesh", "spline-v-cone",
                   "spline-closure", "spline-closure-mesh", "spline-closure-ends",
                   "spline-v-cone-mesh", "spline-v-cone-point", "spline-v-cone-point-mesh", "spline-u-cone",
                   "spline-u-cone-mesh", "spline-wavy", "spline-wavy-mesh", "dome-window", "dome-window-mesh",
                   "dome-window-seam", "cone-backtracking", "cone-backtracking-mesh", "cone-backtracking-seam",
                   "wound-before", "wound-before-seam", "wound-before-mesh", "wound-after", "wound-after-seam",
                   "wound-after-mesh", "wound-strips", "wound-strips-mesh", "spindle-window-seam", "torus-off-circle-slit", "torus-offset-axis",
                   "spindle-patch-mixed-branches", "signed-ring-offset-refused",
                   "quarter-grid", "quarter-grid-mesh", "quarter-grid-phase", "quarter-grid-cap-sense", "quarter-grid-cap-sense-mesh"} | {
        f"{case}{suffix}" for case in ("torus-complement", "torus-complement-two", "torus-authored-seams")
        for suffix in ("", "-mesh", "-corner")
    } | {
        f"{case}-native-limitation" for case in ("signed-ring-patch", "hinted-ring-patch", "signed-half-ring", "hinted-half-ring")
    } | {
        f"{case}{suffix}" for case in ("revolved-circle-torus", "revolved-circle-torus-reversed", "revolved-circle-torus-offset")
        for suffix in ("", "-mesh", "-support")
    } | {
        f"{case}{suffix}" for case in ("spline-restart-patch", "spline-restart-band", "spline-seam-touch")
        for suffix in ("", "-mesh", "-knots")
    } | {
        f"{case}{suffix}" for case in ("torus-ring-slit", "torus-tube-slit", "torus-closed-slit",
                                      "half-torus", "spindle-band", "spindle-band-near", "spindle-inner", "spindle-window", *(f"horn-{i}" for i in range(6)),
                                      *(f"near-horn-{i}" for i in range(3)), "spindle-patch-outer", "spindle-patch-negative-major",
                                      "spindle-patch-inner", "spindle-patch-pole", "horn-patch-pole",
                                      "canonical-ring-patch", "signed-quarter-patch", "hinted-quarter-patch")
        for suffix in ("", "-mesh")
    },
    "restarted-splines": {"weighted-cut", "weighted-knot", "spline-cut", "spline-knot", "polyline-cut", "polyline-knot",
                          "unclamped", "errors", "randomized"} | {
        f"decimal-{i}-{cut}" for i in range(4) for cut in ("span", "knot")
    },
}


RECORD_GROUPS = {"thread-root-merge": {"cut-record"}, "setback-rail-limits": {"shallow-raw"},
    "draft-surface": {"box-record", "pin-record", "cone-record", "hole-record", "sphere-record", "side-definition",
                      "oblique-definition", "pin-definition", "back-pull-definition", "cone-definition", "hole-definition",
                      "oblique-moved-definition", "pin-moved-definition", "cone-moved-definition"},
    "draft-spherical-bore": {"full-input", "half-input"},
    "crossing-offset-loops": {f"{case}-input" for case in FIXTURES["crossing-offset-loops"] if not case.startswith("history-")},
    "opening-floor-shells": {f"{case}-input" for case in FIXTURES["opening-floor-shells"]
        if not case.startswith(("history-", "edge-history-"))},
    "rounded-opening-shells": {"round-crossing-input", "round-clear-input", "round-touch-input"},
    "prepared-geometry": {"cylinder-input", "parallel-mesh-input"},
    "draft-solid": {"front-input", "front-and-right-input", "oblique-input", "outward-input", "pin-input", "needle-input",
                    "frustum-input", "bore-input", "both-walls-input", "top-refused-input", "crossed-walls-input",
                    "front-definitions", "front-and-right-definitions", "oblique-definitions", "outward-definitions",
                    "pin-definitions", "needle-definitions", "frustum-definitions", "bore-definitions", "both-walls-definitions",
                    "pin-moved-definitions", "bore-moved-definitions"},
    "fillet-face-recognition": {"rounded-record", "cylinder-record", "split-record", "mixed-record"},
    "offset-reach": {"box-record", "shear-record", "cylinder-record", "sheet-record", "local-pyramid-record", "local-round-record",
                     "local-parallel-cylinders-record"},
    "round-definition-offsets": {"concave-record", "solid-line-record", "solid-chord-record", "solid-ring-record", "solid-sharp-boss-record"},
    "legacy-procedural-blends": {"archived-blend-ascii-data", "archived-blend-little-data", "archived-blend-big-data"},
    "fin-seam-transition": {"seam-93-candidate", "seam-94-candidate"},
                "face-squeeze": {"two-short-arcs-input"},
    "coplanar-face-steps": {"through-floor-stock"} | {
        f"{case}-{part}" for part in ("stock", "cleaned") for case in ("left-up", "left-down", "right-up", "small-left-up",
            "interior-up", "interior-down", "adjacent-up", "disjoint-down", "both-up")},
    "followed-face-rounds": {"no-room-stock"} | {
        f"{case}-{part}" for part in ("stock", "moved") for case in ("top-out", "top-in", "side-out", "top-and-side",
            "boss-out", "boss-in", "boss-in-deeper")},
    "thin-feature-shells": {"square-pin-stock", "round-pin-stock", "two-pins-stock", "mixed-pins-stock",
                            "low-pad-stock", "no-base-room-stock", "thick-pin-stock"},
    "curved-branch-shells": {"thick-round-stock", "shallow-round-stock", "taper-round-stock", "two-round-stock",
                              "mixed-cavities-stock", "taper-apex-stock", "root-collapse-stock"},
    "pinched-curved-shells": {"widen-solo-stock", "widen-gentle-stock", "widen-steep-stock", "widen-consumed-stock",
                               "widen-with-pin-stock", "widen-with-boss-stock", "two-widen-stock", "widen-point-throat-stock",
                               "widen-shallow-base-stock", "widen-overhang-stock"},
    "circular-face-steps": {"disk-up-stock", "disk-down-stock", "two-disks-up-stock", "two-disks-down-stock",
                            "surround-up-stock", "surround-down-stock", "all-up-stock", "disk-through-floor-stock"},
    "curved-profile-face-steps": {"d-up-stock", "d-down-stock", "d-surround-stock", "ellipse-up-stock",
                                  "ellipse-down-stock", "mixed-profile-up-stock"},
    "nested-profile-face-steps": {"ring-up-stock", "ring-down-stock", "center-up-stock", "center-down-stock",
                                  "nested-disk-up-stock", "surround-center-up-stock", "nested-surround-down-stock",
                                  "three-boundaries-stock"},
    "short-edge-contraction": {"hair-record", "below-record", "above-record"},
    "mixed-corner-side-roles": {"sharp-notch-body", "tangent-seam-body"},
    "mixed-corner-rail-predictor": {"short-arc-body"},
    "mixed-corner-rim-topology": {"radius-2-open", "radius-5-open"},
    "mixed-corner-unequal-radii": {"radius-2-5-open", "radius-5-2-open"},
    "mixed-corner-curved-cap": {"curved-cap-source", "curved-cap-open"},
    "mixed-corner-tangent-side": {"source", "half-solid", "four-solid"},
    "transverse-cone-round-end": {"narrowing-source", "narrowing-solid", "widening-source", "widening-solid"},
    "curved-measure-closure": {"cylinder-record", "rim-gap-record", "affine-corner-gap-record", "non-affine-record", "non-affine-corner-gap-record",
        "non-affine-outside-record", "rational-outside-record", "rational-positive-denominator-record"},
    "tolerance-defect-repair": {"hair-record", "gap-record", "cap-record", "cap-gap-record", "low-record",
        "clean-record", "cut-record", "refused-cut-record", "combined-record", "cap-healed"},
    "setback-face-limits": {"spring-leaves-raw", "piece-holds-edge-raw"},
    "edge-turns": {"procedural-skew"},
    "face-continuation": {"bore", "plane", "shifted-plane", "cylinder", "swapped", "cone", "sphere", "torus"},
    "record-queries": {"face-body", "edge-body", "copied-edge-body", "different-support-body",
                       "point-body", "near-body", "disjoint-body", "void-body"},
    "material-parts": {"nested-body", "owned-body", "stock-body", "apart-body", "wire-body"},
    "body-topology-order": {"same-shell-source"},
    "native-binary-brep": {"tagged-wire", "tagged-json", "point-wire", "point-resized-wire", "box-wire", "cylinder-wire",
                           "version-wire", "truncated-wire", "trailing-wire", "runtime-wire", "metadata-wire",
                           "history-wire", "unknown-wire", "geometry-version-wire", "large-float-wire"},
    "native-exact-analytic": {"line-body", "line-bad", "chord-body", "chord-bad", "point-body", "point-bad"},
    "native-rational-chamfer": {"chamfer-source"},
    "native-circular-chamfer": {"cylinder-source", "hollow-inner-source", "concave-boss-source", "frustum-source"},
    "knife-chamfer": {"tip-source", "split-tip-source"},
    "knife-chamfer-dimple": {"dimple-source"},
    "native-sized-chamfer": {"box-source", "cylinder-source", "tilted-source"},
    "native-exact-canal": {"conic-body", "conic-swapped-body", "conic-pair-body", "nodal-quartic-body", "conic-bad",
                           "conic-swapped-bad", "conic-pair-bad", "nodal-quartic-bad", "conic-source", "conic-pair-source",
                           "nodal-quartic-source"},
    "native-geometry-import": {"sphere-body", "cone-body", "torus-body", "placed-body", "ellipse-body", "intersection-body",
                               "intersection-zero-body", "rim-round-body", "rim-round-bad", "procedural-chamfer-body",
                               "procedural-chamfer-bad", "procedural-equal-area-body", "procedural-radius-law-body",
                               "radial-bad", "vertex-bad", "weight-bad", "pcurve-bad", "schema-bad", "order-bad"},
    "first-face-hit": {"box", "disk", "bored", "sphere"},
    "vertex-fans": {"opposite-octants-record"},
    "legacy-brep-file": {"shifted-trim-file", "shifted-end-file", "box-big-file", "lower-ascii-file", "lower-binary-file",
                         "old-30-ascii-file", "old-31-binary-file", "old-32-big-file", "old-offset-30-ascii-file",
                         "old-offset-32-binary-file", "old-curved-offset-file", "old-composite-file"}
                        | {f"{shape}-{encoding}-{data}" for shape in ("box", "sheet", "cylinder", "cavity")
                         for encoding in ("ascii", "binary") for data in ("file", "reference")},
    "face-loop-torus": {f"{key}-record" for key in ("u-band", "u-wrap", "u-reordered", "u-all-forward", "u-all-backward",
                                                    "u-single-forward", "u-single-backward", "u-many", "v-band", "v-wrap",
                                                    "v-reordered", "mixed-winding", "seam-boundary", "coincident-seam", "u-swap",
                                                    "u-conflicting-entries", "u-band-hole", "u-wrap-hole-low", "u-wrap-hole-high",
                                                    "u-backtracking")},
    "face-loop-bands": {f"{key}-record" for key in ("band", "reordered", "reversed", "same-winding", "two-bands", "unpaired",
                                                    "same-station", "swapped", "band-hole", "lower-pole", "upper-pole",
                                                    "lower-pole-point", "upper-pole-point", "segmented-rims", "winding-rims")},
    "point-picks": {"box", "custom", "cylinder"},
    "tangent-chains": {"stadium", "sheet", "box", "kink", "boss-140", "boss-145", "boss-250", "overhang"},
    "setback-short-limits": {"prism-raw"}, "setback-conical-preparation": {"cone-frustum-raw"},
    "setback-conical-insertion": {"cone-frustum-insertion-prepared"},
    "setback-spherical": {"sphere-raw", "sphere-insertion-prepared"},
    "step-file-import": {"names", "topology-names"},
    "setback-curved-boundary": {
    "d-pocket-raw", "bored-d-prism-raw", *(f"{case}-prepared" for case in
        ("d-prism", "knife-edge", "d-pocket", "d-prism-named", "shallow-d-prism", "bored-d-prism"))}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cargo", default="cargo")
    parser.add_argument("--fixture", choices=FIXTURES, default="hollow-cylinder")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    pin = read_pin()
    validate_legacy(pin)

    binaries = {"brep-provenance": "brep_provenance", "boolean-provenance": "brep_provenance", "vector2d": "vector2d", "plane-height": "plane_height", "parameter-box": "parameter_box",
                "axial-section": "axial_section", "step-matrix": "step_matrix", "step-assembly-placement": "step_assembly_placement",
                "planar-import": "planar_import", "step-unlisted": "step_unlisted", "step-file-import": "step_file_import",
                "floating-expansion": "floating_expansion", "step-recovery": "step_recovery",
                "affine-curve-bounds": "affine_curve_bounds", "projected-face-maximum": "projected_face_maximum",
                "point-identity": "point_identity", "surface-certification": "surface_certification",
                "point-set-summary": "point_set_summary", "brep-face-normals": "brep_face_normals",
                "distance-queries": "distance_queries", "extrusion-certification": "extrusion_certification",
                "directional-extent": "directional_extent", "projected-residual": "projected_residual",
                "projected-face-search": "projected_face_search", "projected-wire-search": "projected_wire_search",
                "periodic-extent": "periodic_extent", "extent2d": "extent2d", "projected-box": "projected_box",
                "vector3d": "vector3d", "surface-silhouette": "surface_silhouette",
                "silhouette-field": "silhouette_field", "axis2-placement": "axis2_placement",
                "spline-silhouette-trace": "spline_silhouette_trace",
                "spline-silhouette-discovery": "spline_silhouette_discovery", "polynomial-roots": "polynomial_roots",
                "trimmed-face-silhouettes": "trimmed_face_silhouettes",
                "projected-silhouette-extrema": "projected_silhouette_extrema",
                "point-neighbor-search": "point_neighbor_search", "closest-edge-selection": "closest_edge_selection",
                "pseudo-box-geometry": "pseudo_box_geometry", "face-selection": "face_selection",
                "polar-box-transitions": "polar_box_transitions", "voxel-grid": "voxel_grid",
                "surface-voxel-grid": "surface_voxel_grid", "surface-subdivision-tree": "surface_subdivision_tree",
                "polygon-ray-grid": "polygon_ray_grid", "geometry-ray-index": "geometry_ray_index",
                "local-surface-contacts": "local_surface_contacts", "seeded-surface-rays": "seeded_surface_rays",
                "analytic-plane-queries": "analytic_plane_queries", "planar-projection": "planar_projection",
                "surface-side-measures": "surface_side_measures", "certified-surface-extension": "certified_surface_extension",
                "surface-normal-cone": "surface_normal_cone", "analytic-boundary-extension": "analytic_boundary_extension",
                "surface-side-extensions": "surface_side_extensions", "ball-side-extensions": "ball_side_extensions",
                "blend-section-extension": "blend_section_extension", "spline-chamfer": "spline_chamfer",
                "geometric-queries": "geometric_queries", "dense-nurbs-mesh": "geometric_queries",
                "edge-turns": "edge_turns", "tangent-chains": "tangent_chains",
                "support-end-rules": "support_end_rules", "face-continuation": "face_continuation", "point-picks": "point_picks",
                "first-face-hit": "first_face_hit",
                "face-loop-containment": "face_loop_containment",
                "face-loop-bands": "face_loop_containment",
                "face-loop-torus": "face_loop_containment",
                "uv-curve-evaluation": "face_loop_containment",
                "analytic-surface-poles": "face_loop_containment", "vertex-fans": "face_loop_containment",
                "vertex-fan-blends": "face_loop_containment",
                "vertex-fan-rounds": "face_loop_containment",
                "legacy-brep-file-header": "face_loop_containment",
                "legacy-brep-file": "face_loop_containment",
                "surface-approximation": "surface_approximation",
                "surface-boundary-splits": "surface_boundary_splits",
                "blend-join-gap": "blend_join_gap",
                "blend-rail-splits": "blend_rail_splits",
                "blend-rail-reconnect": "blend_rail_reconnect",
                "rollover-support-edge": "rollover_support_edge",
                "cliff-rollover-rail": "cliff_rollover_rail",
                "cliff-rollover-side": "cliff_rollover_side",
                "extended-cliff-rollover": "extended_cliff_rollover",
                "trimmed-cliff-rollover": "trimmed_cliff_rollover",
                "blend-rollover-steps": "blend_rollover_steps",
                "blend-rail-crossings": "blend_rail_crossings",
                "segmented-rollover-edits": "segmented_rollover_edits",
                "segmented-cliff-insertion": "segmented_cliff_insertion",
                "tangent-rollover-retrace": "tangent_rollover_retrace",
                "tangent-rollover-insertion": "tangent_rollover_insertion",
                "whole-tangent-rollover": "whole_tangent_rollover",
                "fin-seam-transition": "whole_tangent_rollover",
                "revolution-inversion": "revolution_inversion",
                "hermite-span-accuracy": "hermite_span_accuracy",
                "surface-knot-traces": "surface_knot_traces",
                "surface-drop-boundary-moves": "surface_drop_boundary_moves",
                "selected-curve-and-pipe-sweeps": "selected_curve_and_pipe_sweeps",
                "planar-miter-limits": "planar_miter_limits",
                "planar-boolean-strips": "planar_boolean_strips",
                "curved-boolean-strips": "curved_boolean_strips",
                "legacy-procedural-blends": "legacy_procedural_blends",
                "singular-surface-splits": "singular_surface_splits",
                "sphere-trace-spans": "sphere_trace_spans",
                "spline-tangent-contacts": "spline_tangent_contacts",
                "surface-from-parameters": "surface_from_parameters",
                "wrapped-geometry-validation": "wrapped_geometry_validation",
                "continuation-length": "continuation_length",
                "surface-fold-certificate": "surface_fold_certificate",
                "coincident-line-gap": "coincident_line_gap",
                "coincident-line-preclassification": "coincident_line_preclassification",
                "mirror-and-surface-projection": "mirror_and_surface_projection",
                "independent-geometry-transforms": "independent_geometry_transforms",
                "open-plane-cut": "open_plane_cut",
                "edge-wire-copies": "edge_wire_copies",
                "topology-copy-and-closure": "topology_copy_and_closure",
                "closed-region-split": "closed_region_split",
                "spine-region-split": "spine_region_split",
                "automatic-region-assignment": "automatic_region_assignment",
                "imprint-end-continuation": "imprint_end_continuation",
                "mesh-isoparametric-lines": "mesh_isoparametric_lines",
                "bezier-curve-spans": "bezier_curve_spans",
                "curve-subdivision": "curve_subdivision",
                "analytic-curve-geometry": "analytic_curve_geometry",
                "validation-gap-bounds": "validation_gap_bounds",
                "stitch-gap-bounds": "stitch_gap_bounds",
                "primitive-outward": "primitive_outward",
                "healing-tolerances": "healing_tolerances",
                "healing-topology": "healing_topology",
                "healing-degenerate-faces": "healing_degenerate_faces",
                "healing-regions": "healing_regions",
                "tangent-solid-slits": "tangent_solid_slits",
                "support-spatial-queries": "support_spatial_queries",
                "fillet-recognition": "fillet_recognition",
                "fillet-face-recognition": "fillet_face_recognition",
                "round-definition-offsets": "round_definition_offsets",
                "offset-reach": "offset_reach", "draft-surface": "draft_surface", "draft-solid": "draft_solid",
                "draft-spherical-bore": "draft_spherical_bore",
                "crossing-offset-loops": "crossing_offset_loops",
                "opening-floor-shells": "opening_floor_shells",
                "rounded-opening-shells": "rounded_opening_shells",
                "prepared-geometry": "prepared_geometry",
                "surface-control-net-seeds": "surface_control_net_seeds",
                "curves-from-projections": "curves_from_projections",
                "classified-curve-contacts": "classified_curve_contacts",
                "intersection-through-point": "intersection_through_point",
                "three-surface-intersections": "three_surface_intersections",
                "stationary-contacts": "stationary_contacts",
                "prepared-face-queries": "prepared_face_queries",
                "healing-seams": "healing_seams",
                "stitch-closure-report": "stitch_closure_report",
                "trim-curve-loops": "trim_curve_loops",
                "rounded-slab-union": "rounded_slab_union",
                "coincident-surface-cover": "coincident_surface_cover",
                "blend-rollover-classification": "blend_rollover_classification",
                "periodic-surface-parameters": "face_loop_containment",
                "spline-point-placement": "spline_point_placement", "spline-trace-runs": "spline_trace_runs",
                "spline-trace-join": "spline_trace_join", "spline-implicit-field": "spline_implicit_field"}
    binary = binaries.get(args.fixture, "geometry-solidcore-reference")
    features_by_fixture = {"spline-trace-join": "ssi-arc-reference", "spline-implicit-field": "ssi-field-reference",
                           "imprint-end-continuation": "imprint-end-reference",
                           "planar-boolean-strips": "planar-strip-reference",
                           "curved-boolean-strips": "curved-strip-reference",
                           "spline-tangent-contacts": "tangent-contact-reference",
                           "singular-surface-splits": "singular-split-reference",
                           "blend-rollover-classification": "rollover-class-reference", "blend-rollover-steps": "rollover-class-reference"}
    feature = features_by_fixture.get(args.fixture)
    features = ["--features", feature] if feature else []
    command = [
        args.cargo, f'+{pin["rustToolchain"]}', "run", "--quiet", "--locked",
        "--manifest-path", MANIFEST, "--target-dir", ROOT / ".reference" / "solidcore-target",
        "--bin", binary, *features, "--", args.fixture,
    ]
    datasets = {"pole-reach": "rig_tapered_text_cut_over_block_edge", "rivet-sheet": "rig_rivet_flush_heads_sheet"}
    if args.fixture in datasets:
        name = datasets[args.fixture]
        fixture = CHECKOUT / "crates" / "solidcore-tess" / "tests" / "data" / f"{name}.json.gz"
        work = ROOT / ".reference"
        work.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=work) as directory:
            source = Path(directory) / f"{name}.json"
            with gzip.open(fixture, "rb") as compressed, source.open("wb") as unpacked:
                shutil.copyfileobj(compressed, unpacked)
            output = subprocess.check_output([*command, source], cwd=ROOT, text=True)
    elif args.fixture == "geometric-queries":
        corpus = CHECKOUT / "crates" / "solidcore" / "tests" / "kernel_cases" / "surfaces"
        work = ROOT / ".reference"
        work.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=work) as directory:
            for name in ("cov-untrim-sheet-hole-in-place", "cov-untrim-solid-top-face-copied-out",
                         "cov-untrim-cylinder-sheet-hole-in-place"):
                fixture = corpus / f"{name}.bodies.json.gz"
                source = Path(directory) / f"{name}.json"
                with gzip.open(fixture, "rb") as compressed, source.open("wb") as unpacked:
                    shutil.copyfileobj(compressed, unpacked)
            output = subprocess.check_output([*command, directory], cwd=ROOT, text=True)
    else:
        output = subprocess.check_output(command, cwd=ROOT, encoding="utf-8")
    observations = {}
    records = {}
    record_groups = RECORD_GROUPS.get(args.fixture, set())
    for line in output.splitlines():
        key, *values = line.split("\t")
        if key in record_groups:
            records[key] = json.loads(values[0])
        else:
            observations[key] = [float(value) for value in values]
    if observations.keys() != FIXTURES[args.fixture]:
        raise ValueError(f"Unexpected observation groups for {args.fixture}")
    if records.keys() != record_groups:
        raise ValueError(f"Unexpected record groups for {args.fixture}")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    data = {"sourceCommit": pin["legacyFixtureCommit"], "rustToolchain": pin["rustToolchain"], "observations": observations}
    if records:
        data["records"] = records
    args.output.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
