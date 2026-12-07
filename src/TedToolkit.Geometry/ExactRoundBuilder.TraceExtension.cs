// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_solver/trace_reach.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Computes how far a blend trace can extend the two directions of a support chart.</summary>
    /// <param name="support">The unoffset supporting surface, or null when only the extension factor applies.</param>
    /// <param name="domain">The finite parameter rectangle used by the trace.</param>
    /// <param name="traceReach">The minimum model-space reach in the directions marked across the edge.</param>
    /// <param name="extensionFactor">The ordinary extension per end as a fraction of that axis's domain width.</param>
    /// <param name="acrossU">Whether U runs across the edge and receives the model-space reach.</param>
    /// <param name="acrossV">Whether V runs across the edge and receives the model-space reach.</param>
    /// <returns>The extension per end in U and V units.</returns>
    /// <remarks>
    /// The reach is converted using each middle isocurve's endpoint chord. On an open middle isocurve
    /// that turns back toward itself, the closest approach of its two outgoing tangent rays caps the extension.
    /// Choose the two across-edge flags for the specific support when tracing a blend.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The domain, reach, or extension factor is invalid.</exception>
    /// <exception cref="ArithmeticException">A required derivative or the resulting extension exceeds double precision.</exception>
    public static Vector2d GetBlendTraceExtension(ISurface3d? support, Bounds2d domain, double traceReach = 0,
        double extensionFactor = .5, bool acrossU = true, bool acrossV = true)
    {
        if (!(domain.IsValid && domain.IsBounded && double.IsFinite(domain.Width) && double.IsFinite(domain.Height) &&
            domain.Width > 0 && domain.Height > 0))
            throw new ArgumentOutOfRangeException(nameof(domain));
        if (!(traceReach >= 0 && double.IsFinite(traceReach)))
            throw new ArgumentOutOfRangeException(nameof(traceReach));
        if (!(extensionFactor >= 0 && double.IsFinite(extensionFactor)))
            throw new ArgumentOutOfRangeException(nameof(extensionFactor));

        var mid = domain.Midpoint;
        var u = Measure(domain.Width, alongU: true, acrossU, new(domain.Min.X, mid.Y), new(domain.Max.X, mid.Y));
        var v = Measure(domain.Height, alongU: false, acrossV, new(mid.X, domain.Min.Y), new(mid.X, domain.Max.Y));
        if (!double.IsFinite(u) || !double.IsFinite(v))
            throw new ArithmeticException("The blend trace extension exceeds double precision.");
        return new(u, v);

        double Measure(double width, bool alongU, bool across, Point2d low, Point2d high)
        {
            const double collapseTolerance = 1e-6;
            var extent = extensionFactor * width;
            if (support is null)
                return extent;

            var a = EvaluateTraceEnd(support, low, SplineKnotSide.Right);
            var b = EvaluateTraceEnd(support, high, SplineKnotSide.Left);
            var chord = b.Point.OffsetFrom(a.Point);
            var distance = chord.Length;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The support's middle chord exceeds double precision.");
            if (distance <= collapseTolerance)
                return extent;

            if (across && traceReach > 0)
                extent = Math.Max(extent, traceReach * (width / distance));

            var da = alongU ? a.DerivativeU : a.DerivativeV;
            var db = alongU ? b.DerivativeU : b.DerivativeV;
            if (!da.TryGetLengthAndDirection(out var speedA, out var directionA) ||
                !db.TryGetLengthAndDirection(out var speedB, out var directionB))
                return extent;
            var outward = directionA.Scale(-1);
            var cross = outward.Cross(directionB);
            if (!cross.TryGetLengthAndDirection(out var sine, out var normal))
                return extent;
            var forwardA = chord.Cross(directionB).Dot(normal) / sine;
            var forwardB = chord.Cross(outward).Dot(normal) / sine;
            if (forwardA > 0 && forwardB > 0)
                extent = Math.Min(extent, Math.Min(forwardA / speedA, forwardB / speedB));
            return extent;
        }
    }

    private static (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateTraceEnd(ISurface3d surface,
        Point2d uv, SplineKnotSide side) => surface switch
    {
        BSplineSurface spline => spline.EvaluateWithDerivatives(uv.X, uv.Y, side, side),
        HomogeneousBSplineSurface spline => spline.EvaluateWithDerivatives(uv.X, uv.Y, side, side),
        _ => surface.EvaluateWithDerivatives(uv.X, uv.Y),
    };
}
