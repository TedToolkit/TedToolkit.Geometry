// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts intersection_reach and least_crossing_sine in surface/normal_cone.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceNormalCones
{
    private const double FineCrossingAngle = .02;
    private const int CrossingWindows = 8;
    private const int MaximumCrossingPieces = 4096;

    /// <summary>Bounds the transverse uncertainty of a curve following the intersection of two supports.</summary>
    /// <param name="curve">The curve carrying the intersection. A general crossing needs certifiable control hulls.</param>
    /// <param name="range">The finite nonempty portion of the curve to check.</param>
    /// <param name="first">The first analytic support.</param>
    /// <param name="second">The second analytic support.</param>
    /// <param name="tolerance">The finite positive transverse uncertainty assigned to the supports.</param>
    /// <param name="cancellationToken">Cancels the geometric proof.</param>
    /// <returns>The upper bound on transverse uncertainty, or null if the crossing could not be certified.</returns>
    /// <remarks>The supports are assumed to intersect along the supplied trace within the applicable uncertainty region.
    /// The proof bounds the least crossing angle across that region and divides the tolerance by its sine.
    /// A plane within 0.02 radians of square to a cylinder's axis can certify the angle globally.</remarks>
    /// <exception cref="ArgumentNullException">A curve or support is null.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static double? GetIntersectionCrossingReach(ICurve3d curve, ParameterInterval range, ISurface3d first,
        ISurface3d second, double tolerance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(tolerance > 0 && double.IsFinite(tolerance) && range.Min < range.Max &&
            double.IsFinite(range.Min) && double.IsFinite(range.Max) &&
            curve.DomainStart <= range.Min && range.Max <= curve.DomainEnd))
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        if (ReadSquareCrossing(first, second) is { } angle)
        {
            var sine = Math.Sin(angle) * (1 - Gamma(4));
            return tolerance / sine * (1 + Gamma(4));
        }

        var knots = curve switch
        {
            BSplineCurve spline => spline.Knots,
            HomogeneousBSplineCurve spline => spline.Knots,
            _ => ReadOnlySpan<double>.Empty,
        };
        var initial = new List<ParameterInterval>();
        var lower = range.Min;
        foreach (var knot in knots)
        {
            if (lower < knot && knot < range.Max)
            {
                if (initial.Count >= MaximumCrossingPieces)
                    return null;
                initial.Add(new(lower, knot));
                lower = knot;
            }
        }
        initial.Add(new(lower, range.Max));

        var radius = 4 * tolerance;
        for (var window = 0; window < CrossingWindows && double.IsFinite(radius); window++, radius *= 4)
        {
            var sine = GetLeastCrossingSine(curve, initial, first, second, radius, cancellationToken);
            if (sine is null)
                return null;
            var reach = Math.BitIncrement(tolerance / sine.Value * (1 + Gamma(4)));
            if (reach <= radius)
                return reach;
        }
        return null;
    }

    // Every cylinder normal is perpendicular to its axis. The smallest crossing
    // angle is therefore bounded over the entire pair, even without a curve hull.
    private static double? ReadSquareCrossing(ISurface3d first, ISurface3d second)
    {
        if (first is CylinderSurface3d)
            (first, second) = (second, first);
        if (first is not PlanarSurface3d plane || second is not CylinderSurface3d cylinder ||
            !plane.TryGetCertifiedNormal(default, out var normal))
            return null;

        var axis = cylinder.Frame.ZAxis;
        var between = Math.Atan2(normal.Direction.Cross(axis).Length, normal.Direction.Dot(axis));
        var lean = Math.Min(between, Math.PI - between);
        // The managed affine plane may have skew axes. Include the error in
        // recovering its normal before applying the kernel's line-angle guard.
        var upper = lean + 2 * Math.Asin(.5 * normal.ErrorBound);
        var angle = Math.PI / 2 - (upper * (1 + Gamma(8)) + Gamma(8));
        return angle >= Math.PI / 2 - FineCrossingAngle ? angle : null;
    }

    private static double? GetLeastCrossingSine(ICurve3d curve, List<ParameterInterval> intervals,
        ISurface3d first, ISurface3d second, double radius, CancellationToken cancellationToken)
    {
        var stack = new Stack<ParameterInterval>(intervals);
        var least = double.PositiveInfinity;
        for (var tried = 0; stack.TryPop(out var range); tried++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (tried >= MaximumCrossingPieces || !TryGetCrossingBall(curve, range, out var center, out var piece))
                return null;

            var ball = Math.BitIncrement((piece + radius) * (1 + Gamma(2)));
            var a = first.GetNormalConeInBall(center, ball);
            var b = second.GetNormalConeInBall(center, ball);
            var midpoint = double.Lerp(range.Min, range.Max, .5);
            var canSplit = piece > radius && range.Min < midpoint && midpoint < range.Max;
            if (a is { } c1 && b is { } c2)
            {
                var width = c1.HalfAngle + c2.HalfAngle;
                var a1 = c1.Axis;
                var a2 = c2.Axis;
                var angle = Math.Atan2(a1.Cross(a2).Length, Math.Abs(a1.Dot(a2)));
                var separation = angle * (1 - Gamma(8)) - width;
                if (separation > 0 && (width <= FineCrossingAngle || !canSplit))
                {
                    least = Math.Min(least, Math.Sin(separation) * (1 - Gamma(4)));
                    continue;
                }
            }
            if (!canSplit)
                return null;
            stack.Push(new(midpoint, range.Max));
            stack.Push(new(range.Min, midpoint));
        }
        return least > 0 && double.IsFinite(least) ? least : null;
    }

    private static bool TryGetCrossingBall(ICurve3d curve, ParameterInterval range, out Point3d center, out double radius)
    {
        center = default;
        radius = 0;
        if (!CertifiedCurveSegments.TryReadProfile(curve, range, out var nets))
            return false;

        // The profile reader appends both authored endpoints after the finite pieces.
        var lower = Project(nets[^2][0]);
        var upper = Project(nets[^1][0]);
        center = new(Middle(lower.X, upper.X), Middle(lower.Y, upper.Y), Middle(lower.Z, upper.Z));
        if (!center.IsFinite)
            return false;
        var origin = new RoundedVector3d(center);
        foreach (var net in nets)
        foreach (var control in net)
            radius = Math.Max(radius, (Project(control) - origin).Length().High);
        return double.IsFinite(radius);

        static RoundedVector3d Project(RoundedSplineControl control) =>
            new RoundedVector3d(control.X, control.Y, control.Z) / control.Weight;

        static double Middle(RoundedInterval a, RoundedInterval b) =>
            double.Lerp(double.Lerp(a.Low, a.High, .5), double.Lerp(b.Low, b.High, .5), .5);
    }
}
