// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts crossings in solidcore-ops/src/curve.rs and curve_crossings in solidcore/src/intersect/api_intersectors.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    // The native projection passes the same raw vector as the plane normal and the projection direction.
    // Its effective-zero test is applied to their dot product, before the vector is normalized.
    private const double MinimumCrossingDirectionSquared = 1e-12;
    private static readonly BSplineCurve CrossingUnitCircle = new Circle3d(Frame3d.Identity, 1).ToBSplineCurve();

    /// <summary>Finds where two free curves meet in space or in an orthographic projection.</summary>
    /// <param name="a">The first segment, circle, ellipse, polyline, or spatial spline record.</param>
    /// <param name="b">The second segment, circle, ellipse, polyline, or spatial spline record.</param>
    /// <param name="along">The optional projection direction, with finite components of magnitude at most 1e9 and squared length greater than 1e-12.</param>
    /// <param name="tolerance">The finite positive distance tolerance in the space where the curves are compared.</param>
    /// <returns>The parameter pairs in order along <paramref name="a"/>, with both original spatial positions.</returns>
    /// <remarks>
    /// Each curve is searched over its natural range. Segments use [0, 1], conics use radians over one full turn,
    /// polylines use vertex indices, and splines use their active knots. A continuous linear overlap contributes its paired start.
    /// Repeated contacts within tolerance on both traces, including a closed seam, use the earliest result.
    /// </remarks>
    /// <exception cref="ArgumentNullException">Either curve is null.</exception>
    /// <exception cref="ArgumentException">A curve record or the projection direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A curve has no supported free spatial form.</exception>
    /// <exception cref="ArithmeticException">The query exceeds the available precision.</exception>
    public static CurveCrossingRecord[] FindCrossings(CurveRecord a, CurveRecord b, Coordinate3? along = null,
        double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(a);
        ArgumentNullException.ThrowIfNull(b);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        PlaneProjection3d? projection = null;
        if (along is { } direction)
        {
            var vector = ReadVector(direction);
            if (!FitsRayCoordinate(direction, 1e9) || !(vector.LengthSquared > MinimumCrossingDirectionSquared) ||
                !vector.TryNormalizeDirection(out var unit))
                throw new ArgumentException("The projection direction exceeds the supported finite range or has no usable length.", nameof(along));
            projection = PlaneProjection3d.Parallel(default, unit);
        }

        var first = ReadCrossingForm(a);
        var second = ReadCrossingForm(b);
        var candidates = projection is { } plane
            ? ReadProjectedCrossings(first, second, plane, tolerance)
            : ReadSpatialCrossings(first, second, tolerance);
        BSplineCurve.PointQueryMetric? metric = projection is { } image
            ? new BSplineCurve.PointQueryMetric(default, BSplineCurve.GetPointQueryNormal(image))
            : null;
        var kept = new List<CurvePairWitness>();
        var results = new List<CurveCrossingRecord>();
        foreach (var witness in candidates.OrderBy(pair => pair.FirstParameter).ThenBy(pair => pair.SecondParameter))
        {
            if (!WithinCrossingTolerance(witness.FirstPoint, witness.SecondPoint, metric, tolerance) ||
                kept.Any(previous =>
                    WithinCrossingTolerance(previous.FirstPoint, witness.FirstPoint, metric, tolerance) &&
                    WithinCrossingTolerance(previous.SecondPoint, witness.SecondPoint, metric, tolerance)))
                continue;

            kept.Add(witness);
            results.Add(new(ReadCrossingParameter(first, witness.FirstParameter, witness.FirstSide),
                ReadCrossingParameter(second, witness.SecondParameter, witness.SecondSide),
                Write(witness.FirstPoint), Write(witness.SecondPoint)));
        }

        return results.ToArray();
    }

    private static ExactCurveSplineForm ReadCrossingForm(CurveRecord record)
    {
        CheckRayQueryCurve(record);
        var source = CurveConverter.ToKernel(record);
        return ExactCurveSplineForm.Read(source, new(source.DomainStart, source.DomainEnd)) ??
               throw new NotSupportedException("The crossing query requires an exact free spatial curve form.");
    }

    private static IEnumerable<CurvePairWitness> ReadSpatialCrossings(ExactCurveSplineForm a, ExactCurveSplineForm b,
        double tolerance)
    {
        var found = a.Spline.IntersectCurve(b.Spline, tolerance, a.Domain, b.Domain);
        foreach (var point in found.Points)
            yield return new(point.FirstParameter, point.SecondParameter, point.FirstSide, point.SecondSide,
                point.FirstPoint, point.SecondPoint);

        foreach (var witness in ReadLinearCrossingStarts(a.Spline, b.Spline, found.LinearOverlaps))
            yield return witness;
        foreach (var overlap in found.CurvedOverlaps)
            yield return ReadCrossingStart(a.Spline, b.Spline, overlap);
    }

    private static IEnumerable<CurvePairWitness> ReadProjectedCrossings(ExactCurveSplineForm a, ExactCurveSplineForm b,
        PlaneProjection3d projection, double tolerance)
    {
        var found = a.Spline.IntersectProjectedCurve(b.Spline, projection, tolerance, a.Domain, b.Domain);
        foreach (var point in found.Points)
            yield return point.Witness;

        var linear = new List<SplineCurveOverlap>();
        foreach (var overlap in found.Overlaps)
        {
            if (overlap.Kind == ProjectedCurveOverlapKind.Linear)
                linear.Add(new(overlap.FirstParameters, overlap.Start.SecondParameter, overlap.End.SecondParameter,
                    overlap.ProjectedGap));
            else
                yield return overlap.Start;
        }
        foreach (var witness in ReadLinearCrossingStarts(a.Spline, b.Spline, linear))
            yield return witness;
    }

    private static IEnumerable<CurvePairWitness> ReadLinearCrossingStarts(BSplineCurve a, BSplineCurve b,
        IReadOnlyList<SplineCurveOverlap> overlaps)
    {
        if (overlaps.Count < 2)
        {
            foreach (var overlap in overlaps)
                yield return ReadCrossingStart(a, b, overlap);
            yield break;
        }

        // Group by the spatial continuity blocks before using the overlap join's roundoff allowance.
        // Different depths at a full knot can project to one point and still define separate overlaps.
        var breaksA = ReadCrossingBreaks(a);
        var breaksB = ReadCrossingBreaks(b);
        var groups = overlaps.GroupBy(overlap => (
            CrossingBlock(breaksA, overlap.FirstParameters.Min, fromLeft: false),
            CrossingBlock(breaksB, overlap.SecondStartParameter, overlap.SecondStartParameter > overlap.SecondEndParameter)));
        foreach (var group in groups)
        foreach (var overlap in BSplineCurve.JoinContinuousOverlaps(group, a, b))
            yield return ReadCrossingStart(a, b, overlap);

        static int CrossingBlock(double[] breaks, double parameter, bool fromLeft)
        {
            var index = Array.BinarySearch(breaks, parameter);
            return index < 0 ? ~index : fromLeft ? index : index + 1;
        }
    }

    private static double[] ReadCrossingBreaks(BSplineCurve curve)
    {
        var breaks = new List<double>();
        foreach (var knot in curve.Knots)
        {
            if ((breaks.Count == 0 || breaks[^1] != knot) && curve.HasPointQueryBreak(knot))
                breaks.Add(knot);
        }
        return breaks.ToArray();
    }

    private static CurvePairWitness ReadCrossingStart(BSplineCurve a, BSplineCurve b, SplineCurveOverlap overlap)
    {
        var t = overlap.FirstParameters.Min;
        var s = overlap.SecondStartParameter;
        var secondSide = s > overlap.SecondEndParameter ? SplineKnotSide.Left : SplineKnotSide.Right;
        return new(t, s, SplineKnotSide.Right, secondSide, a.Evaluate(t), b.Evaluate(s, secondSide));
    }

    private static double ReadCrossingParameter(ExactCurveSplineForm form, double parameter, SplineKnotSide side)
    {
        if (form.KeepsSourceParameters)
            return parameter;
        if (parameter == form.Domain.Min)
            return 0;
        if (parameter == form.Domain.Max)
            return Math.Tau;

        // Both full conics use this unit circle's knots and weights before an affine map.
        // The linear chart fraction selects the turn because it lies in the same quarter as the true angle.
        var point = CrossingUnitCircle.Evaluate(parameter, side);
        var principal = Math.Atan2(point.Y, point.X);
        var approximate = Math.Tau * ((parameter - form.Domain.Min) / form.Domain.Length);
        var turns = Math.Round((approximate - principal) / Math.Tau);
        return Math.Clamp(principal + turns * Math.Tau, 0, Math.Tau);
    }

    private static bool WithinCrossingTolerance(Point3d first, Point3d second, BSplineCurve.PointQueryMetric? metric,
        double tolerance)
    {
        if (metric is { } projected)
            return projected.Between(first, second).Length <= tolerance;

        var delta = first.OffsetFrom(second);
        var scale = delta.MaximumMagnitude;
        if (scale == 0)
            return true;
        if (!double.IsFinite(scale))
            return false;
        return delta.Divide(scale).Length <= tolerance / scale;
    }
}
