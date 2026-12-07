// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the endpoint gap coverage after closed wall sewing in sweep/segments.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep WithCoveredSweepSewingVertexRoundoff(double modelTolerance) =>
        WithCoveredSweepSewingVertexGaps(modelTolerance, []);

    internal Brep WithCoveredSweepSewingVertexGaps(double modelTolerance, ReadOnlySpan<SweepCornerChordAuthority> corners)
    {
        try
        {
            var before = CheckBrep(BrepValidationLevel.Full);
            if (before.IsValid || !before.GeometryChecked ||
                before.ToleranceGaps is not { UnmeasuredGapCount: 0 } gaps ||
                before.Findings.Any(item => item.Severity != BrepValidationSeverity.Warning &&
                    (item.Severity != BrepValidationSeverity.Failure || item.Kind != BrepValidationKind.ToleranceGap ||
                        item.Entity != BrepTopologyEntity.Vertex)))
                return this;

            var limit = Math.Min(Tolerance, modelTolerance);
            var vertexSpan = GetSweepSewingVertexSpan();
            if (!(vertexSpan > 0 && double.IsFinite(vertexSpan)))
                return this;

            var vertices = (BrepVertex[])_vertices.Clone();
            foreach (var issue in gaps.Issues)
            {
                var atEnd = issue.Kind is BrepToleranceGapKind.EndVertexEdge or BrepToleranceGapKind.EndVertexFace;
                if (issue.Vertex is not { } id || GetEdgeUseVertexGap(issue.Occurrence, atEnd) is not { } sample ||
                    sample.Vertex != id)
                    return this;

                Point3d? witness = issue.Kind switch
                {
                    BrepToleranceGapKind.StartVertexEdge or BrepToleranceGapKind.EndVertexEdge => sample.EdgePoint,
                    BrepToleranceGapKind.StartVertexFace or BrepToleranceGapKind.EndVertexFace => sample.FaceFoot?.Point,
                    _ => null
                };
                if (witness is not { } point || !CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, point, out var upper))
                    return this;
                upper = Math.Max(upper, issue.Distance);

                // Bound the world-coordinate roundoff by the modeled span so that translating
                // a small body cannot turn a genuine endpoint mismatch into eligible roundoff.
                var worldScale = Math.Max(sample.VertexPoint.MaximumMagnitude, point.MaximumMagnitude);
                var scale = Math.Min(vertexSpan, worldScale);
                var roundoff = ((RoundedInterval)scale).TightMultiply(CertifiedGeometry.Gamma(512)).Low;
                var zone = ((RoundedInterval)upper).TightMultiply(2).TightMultiply(1.1).High;
                if (!(upper <= roundoff))
                {
                    zone = GetSweepCornerChordZone(corners, sample.VertexPoint, point, upper, limit);
                    if (zone == 0)
                        return this;
                }
                if (!(zone <= limit))
                    return this;

                // A vertex's accepted gap is half its stored zone. The native gap gain
                // covers both incident spatial endpoints and incident support feet.
                var vertex = vertices[id.Index];
                if (zone > vertex.Tolerance)
                    vertices[id.Index] = vertex with { Tolerance = zone };
            }

            var covered = new Brep(vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses,
                tolerance: Tolerance);
            return covered.CheckBrep(BrepValidationLevel.Full).IsValid ? covered : this;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
        {
            return this;
        }
    }

    private static double GetSweepCornerChordZone(ReadOnlySpan<SweepCornerChordAuthority> corners,
        Point3d vertex, Point3d witness, double upperGap, double limit)
    {
        var zone = 0d;
        foreach (var corner in corners)
        {
            if (!corner.TryCover(vertex, witness, upperGap, out var candidate))
                continue;
            if (zone != 0 || candidate > limit)
                return 0;
            zone = candidate;
        }
        return zone;
    }

    private double GetSweepSewingVertexSpan()
    {
        var min = new Point3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
        var max = new Point3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
        foreach (var vertex in _vertices)
        {
            var point = vertex.Point;
            if (!point.IsFinite)
                return 0;
            min = new(Math.Min(min.X, point.X), Math.Min(min.Y, point.Y), Math.Min(min.Z, point.Z));
            max = new(Math.Max(max.X, point.X), Math.Max(max.Y, point.Y), Math.Max(max.Z, point.Z));
        }

        return Math.Max(((RoundedInterval)max.X).TightSubtract(min.X).Low,
            Math.Max(((RoundedInterval)max.Y).TightSubtract(min.Y).Low,
                ((RoundedInterval)max.Z).TightSubtract(min.Z).Low));
    }
}

internal readonly record struct SweepCornerChordAuthority(
    RoundedVector3d Center, RoundedVector3d Axis, SweepCornerChordStation First, SweepCornerChordStation Last,
    double Band, RoundedInterval ChordFactor, double EndpointRoundoff)
{
    internal bool TryCover(Point3d vertex, Point3d witness, double upperGap, out double zone)
    {
        zone = 0;
        var from = new RoundedVector3d(vertex) - Center;
        var to = new RoundedVector3d(witness) - Center;
        var axialGap = (new RoundedVector3d(witness) - new RoundedVector3d(vertex)).Dot(Axis);
        if (!(axialGap.Magnitude <= EndpointRoundoff))
            return false;

        var firstRadius = from.Cross(Axis).ScaledLength();
        var lastRadius = to.Cross(Axis).ScaledLength();
        var radius = new RoundedInterval(Math.Max(firstRadius.Low, lastRadius.Low),
            Math.Max(firstRadius.High, lastRadius.High));
        if (!(radius.High < Band) ||
            !(First.Contains(from, EndpointRoundoff) && First.Contains(to, EndpointRoundoff) ||
                Last.Contains(from, EndpointRoundoff) && Last.Contains(to, EndpointRoundoff)))
            return false;

        // Cover the chord of the omitted turn. The stored vertex zone is its diameter.
        var acceptedGap = radius.TightMultiply(ChordFactor).TightMultiply(1.1);
        if (!acceptedGap.IsFinite || !(upperGap <= acceptedGap.Low))
            return false;
        zone = acceptedGap.TightMultiply(2).High;
        return double.IsFinite(zone) && zone > 0;
    }
}

internal readonly record struct SweepCornerChordStation(
    RoundedVector3d Incoming, RoundedVector3d Outgoing, RoundedVector3d OnAxis)
{
    internal bool Contains(RoundedVector3d witness, double tolerance) =>
        (witness - Incoming).ScaledLength().High <= tolerance ||
        (witness - Outgoing).ScaledLength().High <= tolerance ||
        (witness - OnAxis).ScaledLength().High <= tolerance;
}
