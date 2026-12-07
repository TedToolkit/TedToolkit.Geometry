// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineCurve::CreateSimpleOffset, SmCurve::ComputeCrvsNormal, and SmApiOffsetCurve in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Fits a single signed offset with a reference normal inferred from the source.</summary>
    /// <param name="distance">The finite distance, positive right and negative left relative to the inferred normal.</param>
    /// <param name="tolerance">The finite positive model-space fitting tolerance.</param>
    /// <param name="matchParameterization">Whether to measure error at corresponding parameters. Otherwise measure the closest trace distance.</param>
    /// <returns>The fitted spline on the original domain and its largest sampled deviation from the directional offset.</returns>
    /// <remarks>
    /// The normal is estimated from the turns of five chords. A straight curve uses the XY-plane normal, or the
    /// XZ-plane normal when the source direction is parallel to Z. Each interior join requires geometric tangent
    /// continuity. The result retains the full offset trace, including any self-intersections.
    /// The sampled deviation can exceed tolerance when the approximation reaches a minimum-width span.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">An interior join lacks geometric tangent continuity.</exception>
    /// <exception cref="ArithmeticException">The geometry or fit cannot be represented.</exception>
    public (BSplineCurve Curve, double MaximumSampledDeviation) CreateSimpleOffset(
        double distance, double tolerance = .001, bool matchParameterization = false) =>
        CreateSimpleOffsetCore(null, distance, tolerance, matchParameterization);

    /// <summary>Fits a single signed offset using the supplied reference normal.</summary>
    /// <param name="normal">A finite nonzero reference normal.</param>
    /// <param name="distance">The finite distance, positive right and negative left relative to the reference normal.</param>
    /// <param name="tolerance">The finite positive model-space fitting tolerance.</param>
    /// <param name="matchParameterization">Whether to measure error at corresponding parameters. Otherwise measure the closest trace distance.</param>
    /// <returns>The fitted spline on the original domain and its largest sampled deviation from the directional offset.</returns>
    /// <remarks>
    /// Each interior join requires geometric tangent continuity. A circular trace with an aligned normal can
    /// use a rational quadratic representation. The sampled deviation can exceed tolerance at a minimum-width span.
    /// </remarks>
    /// <exception cref="ArgumentException">The reference normal is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">An interior join lacks geometric tangent continuity.</exception>
    /// <exception cref="ArithmeticException">The geometry or fit cannot be represented.</exception>
    public (BSplineCurve Curve, double MaximumSampledDeviation) CreateSimpleOffset(
        Vector3d normal, double distance, double tolerance = .001, bool matchParameterization = false) =>
        CreateSimpleOffsetCore(normal, distance, tolerance, matchParameterization);

    private (BSplineCurve Curve, double MaximumSampledDeviation) CreateSimpleOffsetCore(
        Vector3d? normal, double distance, double tolerance, bool matchParameterization)
    {
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var domain = new ParameterInterval(DomainStart, DomainEnd);
        if (!double.IsFinite(domain.Length))
            throw new ArithmeticException("The spline domain must have finite width.");
        var unit = default(Vector3d);
        if (normal is { } supplied && !supplied.TryNormalizeDirection(out unit))
            throw new ArgumentException("A finite nonzero reference normal is required.", nameof(normal));

        var previous = domain.Min;
        foreach (var knot in Knots[(Degree + 1)..ControlPoints.Length])
        {
            if (knot <= previous || knot >= domain.Max)
                continue;
            if (CurveContinuity.Evaluate(this, knot).Geometric < CurveContinuityOrder.First)
                throw new InvalidOperationException("Simple offsets require tangent continuity at interior spline knots.");
            previous = knot;
        }

        if (distance == 0)
            return (this, 0);
        var reference = normal ?? InferSimpleOffsetNormal(domain);
        if (normal is null)
            unit = reference;
        var offset = new OffsetCurve3d(this, reference, distance);
        if (TrySampleOffsetCircle(domain, tolerance / 100, out var circle, out var sweep) &&
            circle.Frame.ZAxis.Cross(unit).Length <= 1e-6 &&
            TryFitCircularOffset(offset, domain, circle, sweep, unit, tolerance, matchParameterization) is { } fitted)
            return fitted;

        var approximation = offset.ApproximateAsSpline(tolerance, options: new(MatchParameterization: matchParameterization));
        if (approximation.Curve is not BSplineCurve spline)
            throw new ArithmeticException("The directional offset did not produce a Cartesian spline.");
        return (spline, approximation.MaximumSampledDeviation);
    }

    private Vector3d InferSimpleOffsetNormal(ParameterInterval domain)
    {
        Span<Vector3d> chords = stackalloc Vector3d[5];
        var start = Evaluate(domain.Min);
        var previous = start;
        var scale = 0d;
        for (var i = 0; i < chords.Length; i++)
        {
            var next = Evaluate(domain.Evaluate((i + 1d) / chords.Length));
            chords[i] = next.OffsetFrom(previous);
            if (!chords[i].IsFinite)
                throw new ArithmeticException("The sampled spline chord exceeds the finite coordinate range.");
            scale = Math.Max(scale, chords[i].MaximumMagnitude);
            previous = next;
        }

        var normal = default(Vector3d);
        var magnitude = 0d;
        if (scale > 0)
        {
            for (var i = 0; i < chords.Length; i++)
                chords[i] = chords[i].Divide(scale);
            for (var i = 1; i < chords.Length; i++)
                IncludeTurn(chords[i - 1], chords[i]);
            if (start.OffsetFrom(previous).Length <= 16 * PointQueryRoundoff * Math.Max(start.MaximumMagnitude, previous.MaximumMagnitude))
                IncludeTurn(chords[^1], chords[0]);
        }

        if (normal.Length > 32 * PointQueryRoundoff * magnitude && normal.TryNormalizeDirection(out var unit))
            return unit;
        var z = new Vector3d(0, 0, 1);
        return previous.OffsetFrom(start).TryNormalizeDirection(out var direction) && direction.Cross(z).Length < 1e-12
            ? new(0, 1, 0) : z;

        void IncludeTurn(Vector3d before, Vector3d after)
        {
            normal = normal.Add(before.Cross(after));
            magnitude += before.Length * after.Length;
        }
    }

    private bool TrySampleOffsetCircle(ParameterInterval domain, double tolerance, out Circle3d circle, out double sweep)
    {
        var start = Evaluate(domain.Min);
        var middle = Evaluate(domain.Evaluate(.45));
        var far = Evaluate(domain.Evaluate(.9));
        sweep = 0;
        if (!Circle3d.TryCreateThroughPoints(start, middle, far, out circle) ||
            circle.Radius * 1e-6 > start.OffsetFrom(middle).Length + middle.OffsetFrom(far).Length)
            return false;

        var from = circle.Frame.XAxis;
        var normal = circle.Frame.ZAxis;
        var meanRadius = circle.Radius / 11;
        for (var i = 1; i <= 10; i++)
        {
            var radial = Evaluate(domain.Evaluate(i / 10d)).OffsetFrom(circle.Center);
            if (Math.Abs(radial.Length - circle.Radius) > tolerance || Math.Abs(radial.Dot(normal)) > tolerance ||
                !radial.TryNormalizeDirection(out var to))
                return false;
            var increment = Math.Atan2(normal.Dot(from.Cross(to)), from.Dot(to));
            if (increment < -32 * PointQueryRoundoff)
                return false;
            sweep += Math.Max(0, increment);
            meanRadius += radial.Length / 11;
            from = to;
        }
        if (!(sweep > 0 && sweep <= Math.Tau + 128 * PointQueryRoundoff && double.IsFinite(meanRadius)))
            return false;
        sweep = Math.Min(sweep, Math.Tau);
        circle = new(circle.Frame, meanRadius);
        return true;
    }

    private static (BSplineCurve Curve, double MaximumSampledDeviation)? TryFitCircularOffset(
        OffsetCurve3d offset, ParameterInterval domain, Circle3d source, double sweep, Vector3d normal,
        double tolerance, bool matchParameterization)
    {
        var frame = source.Frame;
        var signedRadius = source.Radius + (frame.ZAxis.Dot(normal) < 0 ? -offset.Distance : offset.Distance);
        var radius = Math.Abs(signedRadius);
        if (!double.IsFinite(radius))
            return null;
        BSplineCurve candidate;
        if (radius < tolerance)
            candidate = new(1, [source.Center, source.Center], [domain.Min, domain.Min, domain.Max, domain.Max]);
        else
        {
            if (signedRadius < 0 && !Frame3d.TryCreateFromStep(source.Center, frame.ZAxis, frame.XAxis.Scale(-1), out frame))
                return null;
            candidate = new CircularArc3d(new Circle3d(frame, radius), 0, sweep).ToBSplineCurve().Reparameterize(domain);
        }

        var deviation = 0d;
        var options = new CurvePointSearchOptions(SingleResult: true);
        for (var i = 0; i <= 16; i++)
        {
            var parameter = domain.Evaluate(i / 16d);
            var point = offset.Evaluate(parameter);
            var gap = candidate.Evaluate(parameter).OffsetFrom(point).Length;
            if (!matchParameterization && gap > 0)
                gap = Math.Min(gap, candidate.SolvePoint(point, options).Single().Distance);
            if (!(gap <= tolerance))
                return null;
            deviation = Math.Max(deviation, gap);
        }
        return (candidate, deviation);
    }
}
