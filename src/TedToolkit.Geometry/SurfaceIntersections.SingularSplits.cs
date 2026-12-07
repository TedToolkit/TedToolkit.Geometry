// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Follows SolidCore's intersect/surface_intersector/singular_splits.rs.
namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Splits a spline section at interior points where the surface normals become parallel and diverge on both sides.</summary>
    /// <param name="first">The surface for <see cref="SplineSurfaceIntersectionCurve.FirstParameters"/>.</param>
    /// <param name="second">The surface for <see cref="SplineSurfaceIntersectionCurve.SecondParameters"/>.</param>
    /// <param name="section">The spatial curve and planar UV splines on the same active interval, with finite nonnegative lift bounds.</param>
    /// <param name="tolerance">The finite positive model-space tolerance. A cut must be farther than ten times this value from both section ends.</param>
    /// <param name="cancellationToken">Cancels sampling, refinement, or lift certification.</param>
    /// <returns>The pieces in parameter order, or the original section alone if no certified cut is available.</returns>
    /// <remarks>Crossing and near-tangent sections are eligible. The cuts preserve the parameterization and keep the knots in the interior of each piece.</remarks>
    /// <exception cref="ArgumentNullException">A surface, the section, or one of its curves is null.</exception>
    /// <exception cref="ArgumentException">The section has mismatched domains, nonplanar parameter curves, or invalid lift bounds.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SplineSurfaceIntersectionCurve[] SplitAtSingularPoints(BSplineSurface first, BSplineSurface second,
        SplineSurfaceIntersectionCurve section, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ArgumentNullException.ThrowIfNull(section);
        ArgumentNullException.ThrowIfNull(section.Curve);
        ArgumentNullException.ThrowIfNull(section.FirstParameters);
        ArgumentNullException.ThrowIfNull(section.SecondParameters);
        ValidateSectionTolerance(tolerance);
        if (!IsSynchronized(section.FirstParameters) || !IsSynchronized(section.SecondParameters) ||
            !IsFiniteNonnegative(section.FirstLiftDeviationBound) || !IsFiniteNonnegative(section.SecondLiftDeviationBound))
            throw new ArgumentException("A section requires planar parameter curves on its active interval and finite nonnegative lift bounds.", nameof(section));
        cancellationToken.ThrowIfCancellationRequested();
        return ReferenceEquals(first, second) ? [section] : FindSingularSectionPieces(first, second, section, tolerance, cancellationToken) ?? [section];

        bool IsSynchronized(BSplineCurve curve)
        {
            if (curve.DomainStart != section.Curve.DomainStart || curve.DomainEnd != section.Curve.DomainEnd)
                return false;
            foreach (var point in curve.ControlPoints)
                if (point.Z != 0)
                    return false;
            return true;
        }

        static bool IsFiniteNonnegative(double value) => double.IsFinite(value) && value >= 0;
    }

    private static SplineSurfaceIntersectionCurve[]? FindSingularSectionPieces(BSplineSurface first, BSplineSurface second,
        SplineSurfaceIntersectionCurve section, double tolerance, CancellationToken cancellationToken)
    {
        if (section.Kind is not (SplineSectionKind.Crossing or SplineSectionKind.NearTangent))
            return null;

        const int samplesPerSpan = 8;
        const double minimumRise = 1e-3;
        var spatial = section.Curve;
        var start = spatial.DomainStart;
        var end = spatial.DomainEnd;
        var samples = new List<(double Parameter, double Sine)>();
        var spanStart = start;
        foreach (var knot in spatial.Knots)
        {
            if (knot <= spanStart || knot > end)
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            for (var i = 0; i < samplesPerSpan; i++)
            {
                var t = double.Lerp(spanStart, knot, i / (double)samplesPerSpan);
                if (samples.Count == 0 || samples[^1].Parameter < t && t < knot)
                    samples.Add((t, ReadSine(t)));
            }
            spanStart = knot;
        }
        samples.Add((end, ReadSine(end)));
        if (samples.Count < 3)
            return null;

        // Keep the largest angle after each sample so that successive troughs need only one pass.
        var riseAfter = new double[samples.Count];
        for (var i = samples.Count - 2; i >= 0; i--)
            riseAfter[i] = Math.Max(riseAfter[i + 1], samples[i + 1].Sine);

        var firstPoint = spatial.Evaluate(start, SplineKnotSide.Right);
        var lastPoint = spatial.Evaluate(end, SplineKnotSide.Left);
        var cuts = new List<double>();
        var rise = samples[0].Sine;
        for (var i = 1; i < samples.Count - 1; i++)
        {
            var current = samples[i].Sine;
            if (rise > minimumRise && riseAfter[i] > minimumRise && current >= 0 &&
                current <= samples[i - 1].Sine && current < samples[i + 1].Sine)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var t = RefineSingularMinimum(ReadSine, samples[i - 1].Parameter, samples[i + 1].Parameter);
                var point = spatial.Evaluate(t);
                if (ReadSine(t) is >= 0 and < 1e-6 && (cuts.Count == 0 ? start : cuts[^1]) < t && t < end &&
                    point.OffsetFrom(firstPoint).Length > 10 * tolerance && point.OffsetFrom(lastPoint).Length > 10 * tolerance)
                {
                    cuts.Add(t);
                    rise = current;
                }
            }
            rise = Math.Max(rise, current);
        }

        if (cuts.Count == 0)
            return null;
        cuts.Add(end);
        var pieces = new SplineSurfaceIntersectionCurve[cuts.Count];
        try
        {
            for (var i = 0; i < cuts.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var range = new ParameterInterval(i == 0 ? start : cuts[i - 1], cuts[i]);
                var curve = spatial.Extract(range);
                var uv1 = section.FirstParameters.Extract(range);
                var uv2 = section.SecondParameters.Extract(range);
                var limit1 = Math.Max(tolerance, section.FirstLiftDeviationBound);
                var limit2 = Math.Max(tolerance, section.SecondLiftDeviationBound);
                if (!BoundLift(curve, uv1, first, range, limit1, out var gap1) ||
                    !BoundLift(curve, uv2, second, range, limit2, out var gap2))
                    return null;
                pieces[i] = new(curve, uv1, uv2, Math.Max(gap1, section.FirstLiftDeviationBound),
                    Math.Max(gap2, section.SecondLiftDeviationBound), section.Kind);
            }
        }
        catch (ArithmeticException)
        {
            return null;
        }
        return pieces;

        bool BoundLift(BSplineCurve curve, BSplineCurve uv, BSplineSurface surface, ParameterInterval range, double limit, out double bound) =>
            curve.TryBoundLiftGap(uv, surface, out bound, range, resolution: limit / 4, sufficientBound: limit,
                cancellationToken: cancellationToken) && bound <= limit;

        double ReadSine(double t) =>
            TryReadSingularNormal(first, section.FirstParameters, t, out var a) &&
            TryReadSingularNormal(second, section.SecondParameters, t, out var b) ? a.Cross(b).Length : -1;
    }

    private static bool TryReadSingularNormal(BSplineSurface surface, BSplineCurve parameters, double t, out Vector3d normal)
    {
        const SplineKnotSide left = SplineKnotSide.Left;
        var uv = parameters.Evaluate(t);
        normal = default;
        return surface.ActiveSurfaceBounds.Contains(new(uv.X, uv.Y)) &&
            surface.TryEvaluateNormal(uv.X, uv.Y, out normal, left, left);
    }

    private static double RefineSingularMinimum(Func<double, double> sine, double left, double right)
    {
        var golden = (Math.Sqrt(5) - 1) / 2;
        var c = right - golden * (right - left);
        var d = left + golden * (right - left);
        var atC = sine(c);
        var atD = sine(d);
        for (var i = 0; i < 80 && right - left > 1e-12 * (1 + Math.Abs(left)); i++)
        {
            if (atC < atD)
            {
                right = d;
                (d, atD) = (c, atC);
                c = right - golden * (right - left);
                atC = sine(c);
            }
            else
            {
                left = c;
                (c, atC) = (d, atD);
                d = left + golden * (right - left);
                atD = sine(d);
            }
        }
        return double.Lerp(left, right, .5);
    }
}
