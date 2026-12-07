// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/band_room.rs.

using System.Collections.Immutable;
using Interval = TedToolkit.Geometry.RoundedInterval;
using EnclosedVector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

/// <summary>Bounds the largest round radius whose contact band stays inside the two faces.</summary>
/// <param name="Lower">The radius through which the band is proved to fit.</param>
/// <param name="Upper">The radius above which the band cannot fit. This can be positive infinity.</param>
public readonly record struct RoundBandRoom(double Lower, double Upper);

/// <summary>Classifies the boundary at an end of the guiding edge.</summary>
public enum RoundBandEndKind
{
    /// <summary>The available bounds cannot decide the end condition.</summary>
    Undecided,
    /// <summary>The adjacent sides are square to the edge within the model tolerance.</summary>
    Square,
    /// <summary>At least one face tapers to a point at this end.</summary>
    ClosesToPoint,
}

/// <summary>An end classification and its radius bounds when the end is square.</summary>
public readonly record struct RoundBandEnd(RoundBandEndKind Kind, RoundBandRoom? Room = null);

/// <summary>The capacity of a straight round band in the requested direction and station order.</summary>
public sealed record RoundBandCapacity(BrepVertexId Start, BrepVertexId End, RoundBandEnd AtStart, RoundBandEnd AtEnd,
    ImmutableArray<RoundBandRoom> Stations);

/// <summary>Identifies a geometric refusal when measuring a round band or checking its radius law.</summary>
public enum RoundBandRefusal
{
    /// <summary>An end leans past the edge or lacks a single straight boundary on each face.</summary>
    UnsupportedEnd,
    /// <summary>The faces close to a point at both ends.</summary>
    FacesCloseAtBothEnds,
    /// <summary>The radius was proved too large at a requested station.</summary>
    RadiusExceedsRoom,
}

/// <summary>Reports the geometric location and limits of a refused round band.</summary>
public sealed class RoundBandException : InvalidOperationException
{
    internal RoundBandException(string message, RoundBandRefusal refusal, BrepEdgeId edge,
        BrepVertexId? vertex = null, double? lean = null, double? fraction = null, double? largestProvedRadius = null)
        : base(message) => (Refusal, Edge, Vertex, Lean, Fraction, LargestProvedRadius) =
            (refusal, edge, vertex, lean, fraction, largestProvedRadius);

    /// <summary>Gets the geometric reason for refusal.</summary>
    public RoundBandRefusal Refusal { get; }
    /// <summary>Gets the guiding edge.</summary>
    public BrepEdgeId Edge { get; }
    /// <summary>Gets the refused endpoint, when applicable.</summary>
    public BrepVertexId? Vertex { get; }
    /// <summary>Gets the measured outward lean for a straight refused endpoint.</summary>
    public double? Lean { get; }
    /// <summary>Gets the refused station measured from the requested start, when applicable.</summary>
    public double? Fraction { get; }
    /// <summary>Gets the radius proved to fit at the refused station, when applicable.</summary>
    public double? LargestProvedRadius { get; }
}

public sealed partial class Brep
{
    /// <summary>Measures the radius available for a round along a straight edge between two planar faces.</summary>
    /// <param name="edge">The guiding edge, used once by each face.</param>
    /// <param name="start">The edge vertex from which station fractions increase.</param>
    /// <param name="stations">Fractions strictly between zero and one, in the requested result order.</param>
    /// <returns>Certified room at each station and the classification of both ends.</returns>
    /// <exception cref="ArgumentException">The start is not on the edge or a fraction is outside the open interval.</exception>
    /// <exception cref="NotSupportedException">The edge does not join two regular, distinct planar sides.</exception>
    /// <exception cref="RoundBandException">An end leans away or both ends close to points.</exception>
    public RoundBandCapacity GetRoundBandRoom(BrepEdgeId edge, BrepVertexId start, ReadOnlySpan<double> stations)
    {
        foreach (var fraction in stations)
            if (!(fraction > 0 && fraction < 1))
                throw new ArgumentOutOfRangeException(nameof(stations), "Station fractions must be strictly inside the edge.");

        var band = ReadRoundBand(edge, start);
        var first = band.End(atStart: true);
        var last = band.End(atStart: false);
        if (first.Kind == RoundBandEndKind.ClosesToPoint && last.Kind == RoundBandEndKind.ClosesToPoint)
            throw new RoundBandException("The band closes to a point at both ends.", RoundBandRefusal.FacesCloseAtBothEnds, edge);

        var rooms = ImmutableArray.CreateBuilder<RoundBandRoom>(stations.Length);
        foreach (var fraction in stations)
            rooms.Add(band.AtStation(fraction));
        return new(start, band.Last, first, last, rooms.MoveToImmutable());
    }

    /// <summary>Refuses a spline radius law where a requested station is proved to exceed the available band.</summary>
    /// <param name="edge">The guiding edge between the planar faces.</param>
    /// <param name="start">The origin of the supplied station fractions and of the radius law.</param>
    /// <param name="stations">Fractions in the closed interval from zero to one, checked in input order.</param>
    /// <param name="law">The normalized spline radius law.</param>
    /// <remarks>The check uses the upper room bound. End conditions with undecided or unsupported reach are skipped.</remarks>
    /// <exception cref="RoundBandException">The radius is too large at one of the stations.</exception>
    /// <exception cref="NotSupportedException">This edge has no supported planar band geometry.</exception>
    public void ValidateRoundBandLaw(BrepEdgeId edge, BrepVertexId start, ReadOnlySpan<double> stations, SplineRadiusLaw law)
    {
        ArgumentNullException.ThrowIfNull(law);
        foreach (var fraction in stations)
            if (!(fraction >= 0 && fraction <= 1))
                throw new ArgumentOutOfRangeException(nameof(stations), "Station fractions must lie on the edge.");

        var band = ReadRoundBand(edge, start);
        foreach (var fraction in stations)
        {
            RoundBandRoom? room = fraction is 0 or 1 ? ReadEnd() : band.AtStation(fraction);
            if (room is { } reached && law.EncloseRadius(fraction).Low > reached.Upper)
                throw new RoundBandException("The radius exceeds the available band.", RoundBandRefusal.RadiusExceedsRoom, edge,
                    fraction: fraction, largestProvedRadius: reached.Lower);

            RoundBandRoom? ReadEnd()
            {
                var end = band.End(fraction == 0, measureUnsupported: false);
                return end.Kind == RoundBandEndKind.ClosesToPoint ? default(RoundBandRoom) : end.Room;
            }
        }
    }

    private RoundBand ReadRoundBand(BrepEdgeId edgeId, BrepVertexId start)
    {
        var edge = RequireEdgeForQuery(edgeId);
        if (edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b)
            throw new NotSupportedException("The guiding edge must have distinct endpoints.");
        var end = start == a ? b : start == b ? a : throw new ArgumentException("The vertex is not an endpoint of the edge.", nameof(start));
        var rail = ReadBandBoundary(edgeId);
        var uses = GetRadialEdgeUses(edgeId);
        if (!rail.Straight || uses.Length != 2 || uses[0].Face == uses[1].Face)
            throw new NotSupportedException("A straight edge must bound each of two distinct planar faces once.");

        var from = EnclosedVector.From(GetVertex(start).Point);
        var to = EnclosedVector.From(GetVertex(end).Point);
        var axis = (to - from).Normalize();
        var first = ReadSide(uses[0]);
        var second = ReadSide(uses[1]);
        var cosine = first.Direction.Dot(second.Direction);
        if (!(cosine.Low > -1 && cosine.High < 1))
            throw new NotSupportedException("The wedge angle cannot be separated from a tangent connection.");
        var factor = EnclosedVector.SquareRoot(((Interval)1 - cosine) / ((Interval)1 + cosine));
        return new(edgeId, start, end, from, to, axis, factor, Math.Max(Tolerance, edge.Tolerance), [first, second]);

        RoundBandSide ReadSide(BrepEdgeUseReference occurrence)
        {
            var face = GetFace(occurrence.Face);
            if (face.ProceduralBlend is not null || !TryReadBandNormal(face, out var plane) ||
                !TryGetEdgeUseBinormal(occurrence, edge.Interval.Evaluate(.5), new(occurrence.Face, false), out var frame,
                    projectWhenTrimMissing: true))
                throw new NotSupportedException("The face does not supply a planar inward direction.");

            var direction = plane.Cross(axis).Normalize();
            var sense = direction.Dot(EnclosedVector.From(frame.Binormal));
            if (sense.High < -.5)
                direction *= -1;
            else if (!(sense.Low > .5))
                throw new NotSupportedException("The inward side of the face cannot be resolved.");

            var boundary = GetFaceEdgeIds(occurrence.Face).Where(id => id != edgeId).Distinct().Select(ReadBandBoundary).ToArray();
            return new(direction, boundary);
        }
    }

    private static bool TryReadBandNormal(BrepFace face, out EnclosedVector normal)
    {
        if (face.Plane is { } plane)
        {
            normal = EnclosedVector.From(plane.AxisU).Cross(EnclosedVector.From(plane.AxisV)).Normalize();
            return normal.IsFinite;
        }
        normal = default;
        if (!face.Surface.IsPlanar(out var fitted, out var deviation))
            return false;
        var controls = face.Surface.ControlPoints;
        var size = 0d;
        foreach (var control in controls)
            size = Math.Max(size, Math.Max(control.MaximumMagnitude, control.OffsetFrom(fitted.Origin).MaximumMagnitude));
        if (!(deviation <= CertifiedGeometry.Gamma(32) * size))
            return false;
        var error = CertifiedGeometry.UnitComponentError;
        normal = new(Around(fitted.Normal.X), Around(fitted.Normal.Y), Around(fitted.Normal.Z));
        return normal.IsFinite;

        Interval Around(double value) => Interval.Outward(value - error, value + error);
    }

    private RoundBandBoundary ReadBandBoundary(BrepEdgeId id)
    {
        var edge = GetEdge(id);
        var a = edge.StartVertex is { } start ? GetVertex(start).Point : default;
        var b = edge.EndVertex is { } end ? GetVertex(end).Point : default;
        var spline = edge.Curve switch
        {
            BSplineCurve curve => curve,
            HomogeneousBSplineCurve curve when curve.TryToBSplineCurve(out var converted) => converted,
            Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d => BrepCurveGeometry.ToBoundedSpline(edge, Brep.DefaultTolerance),
            _ => BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval),
        };
        var controls = spline?.ControlPoints.ToArray();
        var straight = edge.StartVertex.HasValue && edge.EndVertex.HasValue &&
            (edge.Curve is LineSegment3d or Line3d || controls is not null && IsStraight());
        return new(edge.StartVertex, edge.EndVertex, a, b, edge.Tolerance, straight, controls);

        bool IsStraight()
        {
            var delta = b.OffsetFrom(a);
            if (!CertifiedGeometry.TryGetUnitDirection(delta, out var axis))
                return false;
            var g1 = CertifiedGeometry.Gamma(1);
            var g2 = CertifiedGeometry.Gamma(2);
            var axisError = CertifiedGeometry.GetUnitComponentError(g1 * Math.Max(a.MaximumMagnitude, b.MaximumMagnitude), delta.Length);
            foreach (var q in controls!)
            {
                var offset = q.OffsetFrom(a);
                var ea = g2 * (q.MaximumMagnitude + a.MaximumMagnitude);
                var off = offset.Cross(axis).Length;
                var error = (4 * (ea + (offset.MaximumMagnitude + ea) * axisError) +
                    2 * g2 * offset.MaximumMagnitude + CertifiedGeometry.Gamma(5) * off) * (1 + CertifiedGeometry.Gamma(8));
                if (!(off <= error))
                    return false;
            }
            return true;
        }
    }

    private readonly record struct RoundBandBoundary(BrepVertexId? Start, BrepVertexId? End, Point3d A, Point3d B,
        double Tolerance, bool Straight, Point3d[]? Controls);

    private readonly record struct RoundBandSide(EnclosedVector Direction, RoundBandBoundary[] Boundaries);

    private sealed class RoundBand(BrepEdgeId edge, BrepVertexId first, BrepVertexId last, EnclosedVector from,
        EnclosedVector to, EnclosedVector axis, Interval factor, double tolerance, RoundBandSide[] sides)
    {
        internal BrepVertexId Last => last;

        internal RoundBandRoom AtStation(double fraction)
        {
            var point = from + (to - from) * fraction;
            var lower = double.PositiveInfinity;
            var upper = double.PositiveInfinity;
            foreach (var side in sides)
                foreach (var boundary in side.Boundaries)
                {
                    if (boundary.Straight)
                    {
                        var a = EnclosedVector.From(boundary.A) - point;
                        var b = EnclosedVector.From(boundary.B) - point;
                        var h0 = a.Dot(axis);
                        var h1 = b.Dot(axis);
                        if (h0.Low > 0 && h1.Low > 0 || h0.High < 0 && h1.High < 0)
                            continue;
                        var s0 = a.Dot(side.Direction);
                        var s1 = b.Dot(side.Direction);
                        if (!(h0.Low > 0 && h1.High < 0 || h0.High < 0 && h1.Low > 0))
                        {
                            lower = Math.Min(lower, Math.Max(0, Math.Min(s0.Low, s1.Low)));
                            continue;
                        }
                        var weight = h0 / (h0 - h1);
                        var reach = Interval.InterpolateConvex(s0, s1, weight);
                        if (reach.High <= 0)
                            continue;
                        lower = Math.Min(lower, Math.Max(0, reach.Low));
                        if (reach.Low > 0)
                            upper = Math.Min(upper, reach.High);
                    }
                    else if (boundary.Controls is { Length: > 0 } controls)
                    {
                        var height = (EnclosedVector.From(controls[0]) - point).Dot(axis);
                        var reach = (EnclosedVector.From(controls[0]) - point).Dot(side.Direction);
                        foreach (var control in controls.AsSpan(1))
                        {
                            var offset = EnclosedVector.From(control) - point;
                            height = height.Hull(offset.Dot(axis));
                            reach = reach.Hull(offset.Dot(side.Direction));
                        }
                        if (height.Low <= 0 && height.High >= 0 && reach.High > 0)
                            lower = Math.Min(lower, Math.Max(0, reach.Low));
                    }
                    else
                        lower = 0;
                }
            return ToRadius(lower, upper);
        }

        internal RoundBandEnd End(bool atStart, bool measureUnsupported = true)
        {
            var vertex = atStart ? first : last;
            var point = atStart ? from : to;
            var outward = atStart ? axis * -1 : axis;
            var lower = double.PositiveInfinity;
            var upper = double.PositiveInfinity;
            var undecided = false;
            foreach (var side in sides)
            {
                var adjacent = side.Boundaries.Where(boundary => boundary.Start == vertex || boundary.End == vertex).ToArray();
                if (adjacent is not [{ Straight: true, Start: not null, End: not null } boundary])
                    return Unsupported(null);

                var far = EnclosedVector.From(boundary.Start == vertex ? boundary.B : boundary.A) - point;
                var lean = far.Dot(outward);
                var threshold = Math.Max(tolerance, boundary.Tolerance);
                if (lean.Low > threshold)
                    return Unsupported(EnclosedVector.Middle(lean));
                if (lean.High < -threshold)
                    return new(RoundBandEndKind.ClosesToPoint);
                if (!(lean.Low >= -threshold && lean.High <= threshold))
                    undecided = true;
                var reach = far.Dot(side.Direction);
                lower = Math.Min(lower, Math.Max(0, reach.Low));
                upper = Math.Min(upper, Math.Max(0, reach.High));
            }
            return undecided ? new(RoundBandEndKind.Undecided) : new(RoundBandEndKind.Square, ToRadius(lower, upper));

            RoundBandEnd Unsupported(double? lean) => measureUnsupported
                ? throw new RoundBandException("An end of the band has no supported square side.", RoundBandRefusal.UnsupportedEnd,
                    edge, vertex, lean)
                : new(RoundBandEndKind.Undecided);
        }

        private RoundBandRoom ToRadius(double lower, double upper)
        {
            var lowerBound = lower == 0 || double.IsPositiveInfinity(lower) ? lower : Math.BitDecrement(lower * factor.Low);
            var upperBound = Math.BitIncrement(upper * factor.High);
            return new(Math.Max(0, lowerBound), upperBound);
        }
    }
}
