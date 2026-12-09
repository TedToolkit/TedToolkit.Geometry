// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts CurveChain and Polyline in solidcore/src/nurbs/network/sources.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>A directed source curve prepared for a boundary surface network.</summary>
public sealed class BoundaryNetworkCurve
{
    private const double ChainGapTolerance = 1e-6;
    private const int MaximumChainCurves = 1000;
    private const int MaximumJoints = 1024;
    private const int MaximumPoints = 400;
    private const int EdgeChordCount = 16;
    private readonly double[] _joints;

    private BoundaryNetworkCurve(BSplineCurve spline, double[] joints, double gapBound,
        (Point3d Point, double TurnRadians)? sharpestJoint, bool isCollapsedPoint = false,
        BoundaryNetworkEndCondition? endCondition = null)
    {
        Spline = spline;
        _joints = joints;
        GapBound = gapBound;
        SharpestJoint = sharpestJoint;
        IsCollapsedPoint = isCollapsedPoint;
        EndCondition = endCondition;
    }

    /// <summary>Gets the prepared spline in its directed unit parameter domain.</summary>
    public BSplineCurve Spline { get; }

    /// <summary>Gets the ordered unit parameters where the directed chain's spans join.</summary>
    public ReadOnlySpan<double> JointParameters => _joints;

    /// <summary>Gets the position and direction change in radians at the sharpest joint with defined tangents.</summary>
    /// <remarks>For a chain prepared with <see cref="FromChain"/>, this considers the transitions between the supplied pieces.
    /// Equal turns select the first transition in traversal order.</remarks>
    /// <value>The joint and its turn, or <see langword="null"/> when no transition has two defined tangents.</value>
    public (Point3d Point, double TurnRadians)? SharpestJoint { get; }

    /// <summary>Gets the model-space displacement bound from unifying adjoining endpoints.</summary>
    public double GapBound { get; }

    /// <summary>Gets whether this source represents a boundary side collapsed to one point.</summary>
    public bool IsCollapsedPoint { get; }

    internal BoundaryNetworkEndCondition? EndCondition { get; }

    /// <summary>Constrains an outer boundary loft section to meet its adjacent faces tangentially.</summary>
    /// <param name="faces">The neighboring face chain in its authored directions.</param>
    /// <param name="strength">The cross-boundary tangent scale from 0.1 through 3.</param>
    /// <returns>The boundary curve with the supplied tangent condition.</returns>
    /// <exception cref="ArgumentNullException">The adjacent face chain is null.</exception>
    /// <exception cref="ArgumentException">The boundary is a collapsed side.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The strength is outside the supported range.</exception>
    public BoundaryNetworkCurve WithTangentContinuity(BoundaryNetworkFaceChain faces, double strength = 1) =>
        WithFaceContinuity(faces, strength, order: 1);

    /// <summary>Constrains an outer boundary loft section to match the tangent plane and normal curvature of its adjacent faces.</summary>
    /// <param name="faces">The neighboring face chain in its authored directions.</param>
    /// <param name="strength">The cross-boundary tangent scale from 0.1 through 3.</param>
    /// <returns>The boundary curve with the supplied curvature condition.</returns>
    /// <inheritdoc cref="WithTangentContinuity" path="/exception"/>
    public BoundaryNetworkCurve WithCurvatureContinuity(BoundaryNetworkFaceChain faces, double strength = 1) =>
        WithFaceContinuity(faces, strength, order: 2);

    private BoundaryNetworkCurve WithFaceContinuity(BoundaryNetworkFaceChain faces, double strength, int order)
    {
        ArgumentNullException.ThrowIfNull(faces);
        if (IsCollapsedPoint)
            throw new ArgumentException("A collapsed boundary side has no face continuity condition.", nameof(faces));
        if (!(strength >= .1 && strength <= 3))
            throw new ArgumentOutOfRangeException(nameof(strength));
        return new(Spline, _joints, GapBound, SharpestJoint, endCondition: new(faces, strength, order));
    }

    /// <summary>Prepares a point as the outer side of a three-sided boundary loft.</summary>
    /// <param name="point">The finite apex of the loft.</param>
    /// <returns>A collapsed boundary curve in the unit parameter domain.</returns>
    /// <exception cref="ArgumentException">The point is nonfinite.</exception>
    public static BoundaryNetworkCurve FromPoint(Point3d point)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The collapsed boundary point must be finite.", nameof(point));
        return new(new BSplineCurve(1, [point, point], [0, 0, 1, 1]), [], 0, null, isCollapsedPoint: true);
    }

    /// <summary>Prepares a chain of bounded spatial curves in traversal order.</summary>
    /// <param name="pieces">From one to 1000 directed curves and their active intervals.</param>
    /// <param name="cancellationToken">Cancels chain measurement and preparation.</param>
    /// <returns>A single spline with span widths proportional to their measured lengths.</returns>
    /// <remarks>Consecutive pieces must meet within 1e-6 model units. The preceding endpoint supplies the common point.
    /// Interior knots with full multiplicity open new measured spans. Each span keeps its original parameter progression.</remarks>
    /// <exception cref="ArgumentException">The chain count, domains, length, gaps, or joint count is invalid.</exception>
    /// <exception cref="NotSupportedException">A piece has no supported exact spline representation.</exception>
    /// <exception cref="ArithmeticException">A length or joined parameter cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static BoundaryNetworkCurve FromChain(ReadOnlySpan<SurfaceBoundaryEdge> pieces, CancellationToken cancellationToken = default) =>
        PrepareChain(pieces, sampledEdges: false, cancellationToken);

    /// <summary>Prepares a directed edge chain whose boundary stations use chord lengths.</summary>
    internal static BoundaryNetworkCurve FromSampledEdgeChain(ReadOnlySpan<SurfaceBoundaryEdge> pieces, CancellationToken cancellationToken) =>
        PrepareChain(pieces, sampledEdges: true, cancellationToken);

    private static BoundaryNetworkCurve PrepareChain(ReadOnlySpan<SurfaceBoundaryEdge> pieces, bool sampledEdges,
        CancellationToken cancellationToken)
    {
        if (pieces.IsEmpty || (!sampledEdges && pieces.Length > MaximumChainCurves))
            throw new ArgumentException(sampledEdges ? "A boundary edge chain requires at least one piece." :
                "A boundary chain requires one to 1000 pieces.", nameof(pieces));
        var segments = new List<BSplineJoinSegment>();
        var starts = new List<double>();
        var total = 0d;
        var gapBound = 0d;
        BSplineCurve? previous = null;
        BSplineCurve? previousPiece = null;
        (Point3d Point, double TurnRadians)? sharpest = null;
        foreach (var piece in pieces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var curve = piece.Curve;
            var range = piece.Interval;
            if (curve is null || !(double.IsFinite(range.Length) && range.Length > 0 &&
                curve.DomainStart <= range.Min && range.Max <= curve.DomainEnd))
                throw new ArgumentException("Every chain piece requires a finite positive interval on its curve.", nameof(pieces));
            var bounded = sampledEdges && curve is SurfaceIntersectionCurve3d trace
                ? ReadPlanarTraceSpline(trace, range)
                : BrepCurveGeometry.ReadExactAffineSpline(curve, range);
            if (bounded is null && curve is (Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d))
                bounded = BrepCurveGeometry.ToBoundedSpline(curve, range, ChainGapTolerance);
            if (bounded is null)
                throw new NotSupportedException("A boundary chain piece requires an exact spline representation.");
            if (piece.IsReversed)
                bounded = bounded.Reverse();

            if (!sampledEdges)
            {
                if (previousPiece is { } before)
                {
                    var exit = before.EvaluateWithDerivative(before.DomainEnd, SplineKnotSide.Left);
                    var entry = bounded.EvaluateWithDerivative(bounded.DomainStart);
                    IncludeTurn(exit.Point, exit.Derivative, entry.Derivative);
                }
                previousPiece = bounded;
            }

            var knots = bounded.Knots;
            var first = bounded.DomainStart;
            for (var i = bounded.Degree + 1; i < bounded.ControlPoints.Length;)
            {
                var next = i + 1;
                while (next < bounded.ControlPoints.Length && knots[next] == knots[i])
                    next++;
                if (next - i >= bounded.Degree)
                {
                    Append(bounded.Extract(new(first, knots[i])));
                    first = knots[i];
                }
                i = next;
            }
            Append(first == bounded.DomainStart ? bounded : bounded.Extract(new(first, bounded.DomainEnd)));
        }

        if (segments.Count == 0)
            throw new ArgumentException("The chain has no pieces of positive length.", nameof(pieces));
        var joined = BSplineCurve.Join(CollectionsMarshal.AsSpan(segments)) ??
            throw new ArithmeticException("The boundary chain could not be joined.");
        var unit = new ParameterInterval(0, 1);
        var joints = starts.ToArray();
        if (!unit.HasSameBounds(joined.DomainStart, joined.DomainEnd))
            SplineKnots.MapAffine(joints, joints, joined.DomainStart, joined.DomainEnd, unit);
        return new(joined.Reparameterize(unit), joints, gapBound, sharpest);

        void Append(BSplineCurve span)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var length = sampledEdges ? MeasureSampledSpan(span) :
                span.MeasureArcLengthAbsolute(new(span.DomainStart, span.DomainEnd), 1e-12);
            if (length == 0)
                return;
            var end = total + length;
            if (!(end > total && double.IsFinite(end)))
                throw new ArithmeticException("A boundary chain span length cannot be represented.");
            if (previous is { } before)
            {
                if (starts.Count == MaximumJoints)
                    throw new ArgumentException("The chain's joint count exceeds 1024.", nameof(pieces));
                var exit = before.EvaluateJet(before.DomainEnd, SplineKnotSide.Left);
                var entry = span.EvaluateJet(span.DomainStart);
                var distance = exit.Position == entry.Position ? 0 :
                    (new RoundedVector3d(exit.Position) - new RoundedVector3d(entry.Position)).ScaledLength().High;
                if (!(distance <= ChainGapTolerance))
                    throw new ArgumentException("Consecutive boundary curves do not meet within tolerance.", nameof(pieces));
                gapBound = Math.Max(gapBound, distance);
                starts.Add(total);
                if (sampledEdges)
                    IncludeTurn(exit.Position, exit.FirstDerivative, entry.FirstDerivative);
            }
            segments.Add(new(span.Reparameterize(new(total, end))));
            previous = span;
            total = end;
        }

        void IncludeTurn(Point3d point, Vector3d exit, Vector3d entry)
        {
            if (!exit.TryNormalizeDirection(out var outgoing) || !entry.TryNormalizeDirection(out var incoming))
                return;
            var turn = Math.Atan2(outgoing.Cross(incoming).Length, outgoing.Dot(incoming));
            if (sharpest is null || turn > sharpest.Value.TurnRadians)
                sharpest = (point, turn);
        }
    }

    private static BSplineCurve? ReadPlanarTraceSpline(SurfaceIntersectionCurve3d trace, ParameterInterval range)
    {
        if (trace.FirstSurface is not PlanarSurface3d || trace.SecondSurface is not PlanarSurface3d)
            return null;
        var leader = trace.Leader switch
        {
            LineSegment3d or Polyline3d => BrepCurveGeometry.ReadExactAffineSpline(trace.Leader, range),
            BSplineCurve { Degree: 1 } spline when spline.Weights.IsEmpty ||
                                                  spline.Weights.IndexOfAnyExcept(spline.Weights[0]) < 0 => spline.Extract(range),
            _ => null,
        };
        if (leader is not { Degree: 1 } || leader.ControlPoints.Length != 2)
            return null;

        // With two fixed support planes and an affine leader, the three constraint normals
        // are constant and the leader plane's offset is affine in the parameter.
        if (!trace.TryEvaluate(range.Min, out var start) ||
            !trace.TryEvaluate(range.Max, out var end, SplineKnotSide.Left) ||
            start.Point == end.Point)
            throw new ArithmeticException("The planar intersection did not resolve two distinct trace endpoints.");
        return new(1, [start.Point, end.Point], [range.Min, range.Min, range.Max, range.Max]);
    }

    private static double MeasureSampledSpan(BSplineCurve span)
    {
        var range = new ParameterInterval(span.DomainStart, span.DomainEnd);
        var previous = span.Evaluate(range.Min);
        var length = 0d;
        for (var chord = 1; chord <= EdgeChordCount; chord++)
        {
            var point = chord == EdgeChordCount ? span.Evaluate(range.Max, SplineKnotSide.Left) :
                span.Evaluate(range.Evaluate(chord / (double)EdgeChordCount));
            length += point.OffsetFrom(previous).Length;
            previous = point;
        }
        return length;
    }

    /// <summary>Interpolates a directed spatial point list by chord length for a boundary network.</summary>
    /// <param name="points">The finite points in traversal order.</param>
    /// <returns>A clamped spline of degree at most three, on the unit parameter interval.</returns>
    /// <remarks>Consecutive points within 1e-9 model units are merged. A remaining list longer than 400 points is sampled
    /// at 400 equal chord-length stations, including both ends, before interpolation.</remarks>
    /// <exception cref="ArgumentException">A point is invalid or the list has no positive length.</exception>
    /// <exception cref="ArithmeticException">The chord-length interpolation cannot be represented.</exception>
    public static BoundaryNetworkCurve FromPoints(ReadOnlySpan<Point3d> points)
    {
        var distinct = new List<Point3d>(points.Length);
        var stations = new List<double>(points.Length);
        foreach (var point in points)
        {
            if (!point.IsFinite)
                throw new ArgumentException("Every boundary point must be finite.", nameof(points));
            var distance = distinct.Count > 0 ? point.OffsetFrom(distinct[^1]).Length : 0;
            if (distinct.Count != 0 && distance <= 1e-9)
                continue;
            var station = stations.Count == 0 ? 0 : stations[^1] + distance;
            if (!double.IsFinite(station) || stations.Count != 0 && station <= stations[^1])
                throw new ArithmeticException("The boundary point distances cannot be represented.");
            distinct.Add(point);
            stations.Add(station);
        }
        if (distinct.Count < 2)
            throw new ArgumentException("A boundary point list must have positive length.", nameof(points));

        var samples = distinct.Count <= MaximumPoints ? distinct.ToArray() : new Point3d[MaximumPoints];
        if (distinct.Count > MaximumPoints)
        {
            samples[0] = distinct[0];
            samples[^1] = distinct[^1];
            var interval = 0;
            for (var i = 1; i < samples.Length - 1; i++)
            {
                var station = stations[^1] * (i / (samples.Length - 1d));
                while (interval + 1 < stations.Count - 1 && stations[interval + 1] <= station)
                    interval++;
                var fraction = (station - stations[interval]) / (stations[interval + 1] - stations[interval]);
                var a = distinct[interval];
                var b = distinct[interval + 1];
                samples[i] = new(double.Lerp(a.X, b.X, fraction), double.Lerp(a.Y, b.Y, fraction), double.Lerp(a.Z, b.Z, fraction));
            }
        }
        return new(BSplineCurve.Interpolate(samples, Math.Min(3, samples.Length - 1), SplineInterpolationParameterization.ChordLength),
            [], 0, null);
    }
}

internal sealed record BoundaryNetworkEndCondition(BoundaryNetworkFaceChain Faces, double Strength, int Order);
