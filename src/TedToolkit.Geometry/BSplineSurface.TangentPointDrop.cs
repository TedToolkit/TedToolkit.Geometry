// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts drop_points_to_tangent_plane in solidcore/src/surface/surface/p7.rs and its mixed-partial pole repair.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Drops spatial points onto the tangent plane at an anchor and expresses them in its UV chart.</summary>
    /// <param name="u">A finite anchor in the active U interval.</param>
    /// <param name="v">A finite anchor in the active V interval.</param>
    /// <param name="points">The finite spatial points to drop.</param>
    /// <param name="destination">Space for one absolute UV point per input.</param>
    /// <param name="sideU">The evaluation side at an interior U knot.</param>
    /// <param name="sideV">The evaluation side at an interior V knot.</param>
    /// <returns>True when a regular or supported repaired tangent basis projects every point within the usable UV range.</returns>
    /// <remarks>The returned UV points can lie outside the spline domain. They locate points on the linear tangent
    /// chart at the anchor. An exactly collapsed, clamped boundary can use its mixed partial for the missing tangent.
    /// An unresolved basis, out-of-range solve or nonfinite input leaves the destination intact.</remarks>
    /// <exception cref="ArgumentException">The destination is shorter than the input.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An anchor or knot side is invalid.</exception>
    /// <exception cref="ArithmeticException">The anchor position or its partial derivatives exceed the finite range.</exception>
    public bool TryDropPointsToTangentPlane(double u, double v, ReadOnlySpan<Point3d> points, Span<Point2d> destination,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        if (destination.Length < points.Length)
            throw new ArgumentException("Provide space for one projection per input point.", nameof(destination));
        var (anchor, du, dv) = EvaluateWithDerivatives(u, v, sideU, sideV);
        if (points.IsEmpty)
            return true;

        var lengthU = du.Length;
        var lengthV = dv.Length;
        var repairLimit = 1e-11 * (1 + anchor.MaximumMagnitude);
        var shortU = lengthU < repairLimit;
        var shortV = lengthV < repairLimit;
        if (shortU || shortV)
        {
            if (shortU == shortV ||
                !TryReadMixedPoleTangent(u, v, sideU, sideV, fixedU: shortV, repairLimit, out var replacement))
                return false;
            if (shortU)
            {
                du = replacement;
                lengthU = du.Length;
            }
            else
            {
                dv = replacement;
                lengthV = dv.Length;
            }
        }
        var normalU = ScaledVector3d.From(lengthU < 1e-6 ? du.Divide(lengthU) : du);
        var normalV = ScaledVector3d.From(lengthV < 1e-6 ? dv.Divide(lengthV) : dv);
        if (normalU.Cross(normalV).Length.ToDouble() < 1e-12)
            return false;

        Span<Point2d> projected = points.Length <= 32 ? stackalloc Point2d[points.Length] : new Point2d[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            if (!SurfaceParameterDirections.TryResolveParameterDirection(du, dv, points[i].OffsetFrom(anchor), out var step))
                return false;
            var uv = new Point2d(u + step.X, v + step.Y);
            if (!uv.IsFinite)
                return false;
            projected[i] = uv;
        }
        projected.CopyTo(destination);
        return true;
    }

    private bool TryReadMixedPoleTangent(double u, double v, SplineKnotSide sideU, SplineKnotSide sideV,
        bool fixedU, double repairLimit, out Vector3d replacement)
    {
        replacement = default;
        var parameter = fixedU ? u : v;
        var domain = fixedU ? ActiveSurfaceBounds.U : ActiveSurfaceBounds.V;
        var knots = fixedU ? _knotsU : _knotsV;
        if (!(parameter == domain.Min && parameter == knots[0] || parameter == domain.Max && parameter == knots[^1]))
            return false;

        // Equal authored Cartesian controls prove the whole rational boundary is a point, even when
        // the evaluated quotient derivative has a small nonzero roundoff residual.
        var last = parameter == domain.Max;
        var start = !last ? 0 : fixedU ? (ControlPointCountU - 1) * ControlPointCountV : ControlPointCountV - 1;
        var stride = fixedU ? 1 : ControlPointCountV;
        var count = fixedU ? ControlPointCountV : ControlPointCountU;
        for (var i = 1; i < count; i++)
            if (_controlPoints[start + i * stride] != _controlPoints[start])
                return false;

        var mixed = ReadNormalSecondPartials(u, v, sideU, sideV).UV.Coordinates;
        var length = mixed.Length;
        if (length.MagnitudeWithin(ScaledNumber.From(repairLimit)))
            return false;

        // The native synthetic derivative uses the inward sign along the fixed parameter and 1.1 times the repair limit.
        var magnitude = InwardDirection(parameter, domain) * (1.1 * repairLimit);
        replacement = mixed.Scale(ScaledNumber.From(magnitude).Divide(length)).ToVector();
        return replacement.IsFinite && replacement != default;
    }
}
