// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCrvOnSurf::SurfaceCurveMaxDistanceBetween and sm_EvalDistAndDev, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Controls directed comparisons from a surface trace to a spatial curve.</summary>
/// <param name="SampleCount">Zero selects a uniform count based on the curves' knots. Otherwise use at least two samples.</param>
/// <param name="ReverseTarget">Maps the start of the trace interval to the end of the target interval for point-drop seeds.</param>
/// <param name="StopAbove">An optional nonnegative limit. The first normal magnitude or lateral deviation strictly above it ends the search.</param>
/// <param name="DistanceTolerance">A finite nonnegative model-space tolerance for normal-line contact and point drops.</param>
public readonly record struct CurveOnSurfaceGapOptions(
    int SampleCount = 0, bool ReverseTarget = false, double? StopAbove = null, double DistanceTolerance = 0);

/// <summary>A measured gap and the two points used to compute it.</summary>
/// <param name="TraceParameter">The sample parameter on the surface trace.</param>
/// <param name="TraceSide">The side used to evaluate the trace position and its supporting surface normal.</param>
/// <param name="TracePoint">The mapped point on the surface trace.</param>
/// <param name="Target">The matched point, parameter, and side on the spatial curve.</param>
/// <param name="SignedNormalDistance">The component of the trace-to-target offset along the oriented surface normal.</param>
/// <param name="LateralDeviation">The magnitude of the trace-to-target offset in the surface tangent plane.</param>
public readonly record struct CurveOnSurfaceGapWitness(double TraceParameter, SplineKnotSide TraceSide,
    Point3d TracePoint, CurvePointSolution Target, double SignedNormalDistance, double LateralDeviation);

/// <summary>The measured maxima and their curve witnesses.</summary>
/// <param name="NormalWitness">The witness with the largest absolute normal component. Its normal distance retains its sign.</param>
/// <param name="LateralWitness">The witness with the largest lateral component.</param>
/// <param name="ExceededLimit">Whether either component exceeded the optional limit before or at the last sample.</param>
/// <param name="SamplesEvaluated">The number of gap measurements.</param>
public readonly record struct CurveOnSurfaceGapResult(CurveOnSurfaceGapWitness NormalWitness,
    CurveOnSurfaceGapWitness LateralWitness, bool ExceededLimit, int SamplesEvaluated);

public sealed partial class CurveOnSurface
{
    /// <summary>Estimates the largest normal gap and lateral deviation from this surface trace to a spatial curve.</summary>
    /// <param name="target">The bounded portion of a spatial curve to match, using the supported curve-point drop types.</param>
    /// <param name="traceInterval">The closed sample interval, or null for the trace's natural domain.</param>
    /// <param name="targetInterval">The closed target interval, or null for the target's natural domain. Required for an infinite line.</param>
    /// <param name="options">Sampling count, target correspondence, and model-space tolerances.</param>
    /// <returns>Separate witnesses for the largest normal magnitude and largest lateral deviation measured.</returns>
    /// <remarks>
    /// Samples follow increasing trace parameter order. The analytic line and circle paths prefer a contact on the
    /// surface normal segment within 1,000 model units of the sample. Other samples use a bounded point drop seeded
    /// by affine correspondence between the two intervals. A point-sized interval uses one sample. The maxima
    /// are sampling estimates. Same-instance comparisons over the same interval use the midpoint.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The target is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or search option is invalid.</exception>
    /// <exception cref="NotSupportedException">A point drop on the target type is unavailable.</exception>
    /// <exception cref="ArithmeticException">A sample has no usable surface normal, matching point, or finite gap.</exception>
    public CurveOnSurfaceGapResult EstimateMaximumDeviationTo(ICurve3d target, ParameterInterval? traceInterval = null,
        ParameterInterval? targetInterval = null, CurveOnSurfaceGapOptions options = default)
    {
        ArgumentNullException.ThrowIfNull(target);
        if (options.SampleCount < 0 || options.SampleCount == 1 ||
            !(options.DistanceTolerance >= 0 && double.IsFinite(options.DistanceTolerance)) ||
            options.StopAbove is { } limit && !(limit >= 0 && double.IsFinite(limit)))
            throw new ArgumentOutOfRangeException(nameof(options));

        var range = CurveGapQueries.ValidateInterval(this, traceInterval, nameof(traceInterval));
        var targetRange = CurveGapQueries.ValidateInterval(target, targetInterval, nameof(targetInterval));
        if (ReferenceEquals(this, target) && range == targetRange)
        {
            var parameter = range.Evaluate(.5);
            var side = CurveGapQueries.SampleSide(this, range, parameter);
            var point = EvaluateGapPosition(parameter, side, requireNormal: false).Point;
            var witness = new CurveOnSurfaceGapWitness(parameter, side, point,
                new(new(parameter), point, 0) { Side = side }, 0, 0);
            return new(witness, witness, false, 1);
        }

        var count = range.Length == 0 ? 1 : options.SampleCount == 0
            ? checked(22 + ReadBreakSites().Length + CountGapTargetKnots(target))
            : options.SampleCount;
        var normalWitness = default(CurveOnSurfaceGapWitness);
        var lateralWitness = default(CurveOnSurfaceGapWitness);
        var previous = double.NaN;
        var measured = 0;
        for (var i = 0; i < count; i++)
        {
            var fraction = count == 1 ? .5 : i / (count - 1d);
            var parameter = range.Evaluate(fraction);
            if (parameter == previous)
                continue;
            previous = parameter;
            var predicted = targetRange.Evaluate(options.ReverseTarget ? 1 - fraction : fraction);
            var witness = At(parameter);
            if (witness is null && count > 1 && (i == 0 || i == count - 1))
                witness = At(range.Evaluate(i == 0 ? .001 : .999));
            if (witness is not { } sample)
                continue;
            if (measured == 0 || Math.Abs(sample.SignedNormalDistance) > Math.Abs(normalWitness.SignedNormalDistance))
                normalWitness = sample;
            if (measured == 0 || sample.LateralDeviation > lateralWitness.LateralDeviation)
                lateralWitness = sample;
            measured++;

            if (options.StopAbove is { } stop &&
                (Math.Abs(sample.SignedNormalDistance) > stop || sample.LateralDeviation > stop))
                return new(normalWitness, lateralWitness, true, measured);

            CurveOnSurfaceGapWitness? At(double site) => MeasureGap(target, site,
                CurveGapQueries.SampleSide(this, range, site), targetRange, predicted, options.DistanceTolerance);
        }
        if (measured == 0)
            throw new ArithmeticException("No sampled point could be matched on the target curve.");
        return new(normalWitness, lateralWitness, false, measured);
    }

    private CurveOnSurfaceGapWitness? MeasureGap(ICurve3d target, double parameter, SplineKnotSide side,
        ParameterInterval targetRange, double predicted, double tolerance)
    {
        var (point, normal) = EvaluateGapPosition(parameter, side, requireNormal: true);
        var candidate = IntersectGapNormal(target, targetRange, new(point, normal), tolerance) ??
            target.DropPoint(point, new(DistanceTolerance: tolerance, InitialParameter: predicted), targetRange).Solution;
        if (candidate is not { } match)
            return null;
        var offset = match.Point.OffsetFrom(point);
        var signedDistance = offset.Dot(normal);
        var lateralDeviation = offset.Cross(normal).Length;
        if (!double.IsFinite(signedDistance) || !double.IsFinite(lateralDeviation))
            throw new ArithmeticException("The measured gap exceeds the finite coordinate range.");
        return new(parameter, side, point, match, signedDistance, lateralDeviation);
    }

    private (Point3d Point, Vector3d Normal) EvaluateGapPosition(double parameter, SplineKnotSide side, bool requireNormal)
    {
        var location = EvaluateSurfaceLocation(parameter, side);
        var (u, v) = (location.U, location.V);
        var normal = default(Vector3d);
        if (requireNormal && !Surface.TryEvaluateNormal(u.Parameter, v.Parameter, out normal, u.Side, v.Side))
            throw new ArithmeticException("The sampled surface point has no recoverable unit normal.");
        return (Surface.EvaluateDerivatives(u.Parameter, v.Parameter, 0, Span<Vector3d>.Empty, u.Side, v.Side), normal);
    }

    private static int CountGapTargetKnots(ICurve3d target)
    {
        return target switch
        {
            CurveOnSurface trace => trace.ReadBreakSites().Length,
            BSplineCurve spline => CountUnique(spline.Knots),
            HomogeneousBSplineCurve homogeneous => CountUnique(homogeneous.Knots),
            CompositeCurve3d composite => CountUnique(composite.GetKnots()),
            OffsetCurve3d offset => CountUnique(offset.GetKnots()),
            Line3d or LineSegment3d or Parabola3d or Hyperbola3d => 2,
            Circle3d or Ellipse3d => 5,
            CircularArc3d arc => CountArcKnots(arc.EndAngleRadians - arc.StartAngleRadians),
            EllipticalArc3d arc => CountArcKnots(Math.Abs(arc.SweepRadians)),
            _ => 0,
        };

        static int CountUnique(ReadOnlySpan<double> knots)
        {
            var count = 0;
            var previous = double.NaN;
            foreach (var knot in knots)
            {
                if (knot != previous)
                    count++;
                previous = knot;
            }
            return count;
        }

        // Canonical conic splines divide the sweep into segments of at most one quadrant.
        static int CountArcKnots(double width) => 1 + Math.Max(1, (int)Math.Ceiling(width / (Math.PI / 2)));
    }
}
