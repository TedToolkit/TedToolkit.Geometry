# Curve extraction and affine reparameterization

The implementation follows the spline extraction and knot mapping
operations in USD BRep v1.0.2.

| SMLib operation | Managed API |
| --- | --- |
| [`N_CrvExtractCrvSeg`](https://github.com/NVIDIA-Omniverse/usd-brep/blob/9701dd0cf4b8f4fe379290b3032e9407deb220df/source/SMLib/src/NL_CrvTool.cpp) | `BSplineCurve.Extract(interval)` |
| [`N_BasisReparam`](https://github.com/NVIDIA-Omniverse/usd-brep/blob/9701dd0cf4b8f4fe379290b3032e9407deb220df/source/SMLib/src/NL_BasisBasic.cpp) and [`SmBSplineCurve::EditParameterization`](https://github.com/NVIDIA-Omniverse/usd-brep/blob/9701dd0cf4b8f4fe379290b3032e9407deb220df/source/SMLib/src/SmBSplineCurve.cpp) | `BSplineCurve.Reparameterize(domain)` |

## Extraction

`Extract` accepts a positive-width interval inside the active curve
domain. It returns a curve of the same degree parameterized on the
supplied interval, with a clamped knot block at each end. It uses
[split refinement](curve-split.md) at internal cuts and evaluates
the endpoint span's blossom to clamp a retained raw endpoint.
The lower bound takes the right-side position and derivative.
The upper bound takes the left-side position and derivative.
A full-multiplicity break strictly inside the interval retains
its two positions. Extracting the full domain of a clamped curve
returns the original instance.

The pinned extraction treats the raw active upper endpoint as already
clamped. In the uniform unclamped quadratic fixture, it returns the
last original control `(3, 1, 0)` there. C# clamps the active endpoint
and preserves the evaluated endpoint `(2.5, 0, 0)`.
The method uses the supplied bounds exactly. The high-level native
`Trim` snapping and degenerate-span cleanup have their own porting
work.

## Affine parameter mapping

For old active domain `[a, b]` and new domain `[c, d]`, the map is
`v = c + (u - a) * (d - c) / (b - a)`. The control points, weights,
degree, and knot multiplicities are preserved. At matching parameters
the points agree, and the first derivative in the new domain is the
old derivative multiplied by `(b - a) / (d - c)`. The defaults for
left and right limits follow the source curve's knot convention.
An exactly equal active domain returns the original instance.

C# maps the full knot vector, including exterior knots. The pinned
basis operation uses the outer knot width and rewrites the leading
and trailing knot blocks to the new endpoints. In the unclamped
fixture it changes the endpoint geometry. The C# affine map retains
the original shape. The implementation scales the operands before
the multiply-add so the domain widths can differ by more than an
ordinary double-precision ratio can represent. A result that would
collapse distinct knots or exceed the finite parameter range is
rejected.

## Verification

The managed replay also checks 160 generated polynomial and rational
curves through degree eight. It verifies both sides of a cut one
representable parameter from a break, overflowing and underflowing
affine ratios, and active domains with subnormal widths and exterior
knots. Reflected curve extension reuses the extraction implementation.

The pinned suite covers trim and parameter editing inside
`my_test_curve_interface`, and parameter editing also appears within
sweep and topology tests. Those regressions retain their aggregate
test ownership.
