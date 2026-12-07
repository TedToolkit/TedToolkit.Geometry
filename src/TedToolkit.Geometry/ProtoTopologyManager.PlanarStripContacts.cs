// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's boolean/topology_intersector/coincident_strip.rs::strip_contacts.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private static ContactRegion3d[] ReadPlanarStripContacts(List<PreparedFacePair> pairs, double tolerance,
        CancellationToken cancellationToken)
    {
        var crossings = new List<StripDefinition>();
        var definitions = new List<StripDefinition>();
        foreach (var pair in pairs)
        foreach (var (section, coincident) in pair.Sections)
        foreach (var piece in section.Pieces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!coincident && piece.Sources.First.IsOnFace && piece.Sources.Second.IsOnFace)
                crossings.Add(new(section.Curve, piece.Interval, piece.Sources, pair));
            else if (IsEdgeOnFace(piece.Sources.First, piece.Sources.Second) || IsEdgeOnFace(piece.Sources.Second, piece.Sources.First))
                definitions.Add(new(section.Curve, piece.Interval, piece.Sources, pair));
        }
        if (definitions.Count == 0)
            return [];

        var contacts = new List<ContactRegion3d>();
        foreach (var crossing in crossings)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryReadFacePlane(crossing.Pair.First, out var a) || !TryReadFacePlane(crossing.Pair.Second, out var b))
                continue;
            var start = crossing.PointAtStart();
            var end = crossing.PointAtEnd();
            var chord = new LineSegment3d(start, end);
            var axis = end.OffsetFrom(start);
            if (!axis.TryGetLengthAndDirection(out var length, out var direction) || !(length > tolerance))
                continue;
            var hull = ReadStripHull(crossing.Curve, crossing.Interval);
            if (hull.Length == 0 || !Array.TrueForAll(hull, p => StripOffsetDistance(start, direction, default, p) <= tolerance))
                continue;

            var first = crossing.Pair.First;
            var second = crossing.Pair.Second;
            var sidesA = new List<PlanarStripSide>();
            var sidesB = new List<PlanarStripSide>();
            var boundaryA = first.Body.GetFaceEdgeIds(first.Face);
            var boundaryB = second.Body.GetFaceEdgeIds(second.Face);
            foreach (var candidate in definitions)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (candidate.Sources.First.Witness.Edge is { } onA && candidate.Sources.Second.IsOnFace &&
                    candidate.Sources.Second.Witness.Face == second.Face && Array.IndexOf(boundaryA, onA) >= 0 &&
                    ReadStripSide(first, onA, b, second.Body.Tolerance, chord, candidate.Curve, candidate.Interval,
                        tolerance, fromBoundary: false) is { } sideA)
                    sidesA.Add(sideA);
                if (candidate.Sources.Second.Witness.Edge is { } onB && candidate.Sources.First.IsOnFace &&
                    candidate.Sources.First.Witness.Face == first.Face && Array.IndexOf(boundaryB, onB) >= 0 &&
                    ReadStripSide(second, onB, a, first.Body.Tolerance, chord, candidate.Curve, candidate.Interval,
                        tolerance, fromBoundary: false) is { } sideB)
                    sidesB.Add(sideB);
            }
            if (sidesA.Count == 0 && sidesB.Count == 0)
                continue;

            var closure = FindClosingStripSides(sidesA, sidesB, []);
            if (closure is null && sidesB.Count != 0)
                closure = FindClosingStripSides(ReadOwnSides(first, boundaryA, b, second.Body.Tolerance), sidesB, sidesA);
            if (closure is null && sidesA.Count != 0)
                closure = FindClosingStripSides(ReadOwnSides(second, boundaryB, a, first.Body.Tolerance), sidesA, sidesB);
            var sides = sidesA.Concat(sidesB).ToArray();
            foreach (var endpoint in new[] { start, end })
            {
                if (closure is { } closed)
                    AddContact(endpoint, closed.Left.Offset, closed.Right.Offset, Math.Max(closed.Left.Reach, closed.Right.Reach));
                else
                    foreach (var side in sides)
                        if (IsInnermostStripSide(side, sides))
                            AddContact(endpoint, default, side.Offset, side.Reach);
            }

            List<PlanarStripSide> ReadOwnSides((Brep Body, BrepFaceId Face) owner, BrepEdgeId[] edges,
                StripPlane otherPlane, double otherZone)
            {
                var result = new List<PlanarStripSide>();
                foreach (var id in edges)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var edge = owner.Body.GetEdge(id);
                    if (ReadStripSide(owner, id, otherPlane, otherZone, chord, edge.Curve, edge.Interval,
                        tolerance, fromBoundary: true) is { } side)
                        result.Add(side);
                }
                return result;
            }
        }
        return contacts.ToArray();

        static bool IsEdgeOnFace(ProtoBoundaryContact edge, ProtoBoundaryContact face) =>
            edge.Witness.Edge.HasValue && face.IsOnFace;

        void AddContact(Point3d endpoint, Vector3d first, Vector3d second, double radius)
        {
            var a = endpoint.Along(first, 1);
            var b = endpoint.Along(second, 1);
            if (a.IsFinite && b.IsFinite && double.IsFinite(radius))
                contacts.Add(new(new(a, b), radius));
        }
    }

    private static bool TryReadFacePlane((Brep Body, BrepFaceId Face) location, out StripPlane result)
    {
        result = default;
        var face = location.Body.GetFace(location.Face);
        if (face.ProceduralBlend is not null || face.ProceduralSweep is not null)
            return false;
        var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
        return plane is not null && ReadStripPlane(plane, out result);
    }

    private static PlanarStripSide? ReadStripSide((Brep Body, BrepFaceId Face) owner, BrepEdgeId edgeId,
        StripPlane other, double otherZone, LineSegment3d crossing, ICurve3d curve, ParameterInterval interval,
        double tolerance, bool fromBoundary)
    {
        var edge = owner.Body.GetEdge(edgeId);
        var planeTolerance = Math.Max(tolerance, edge.Tolerance + otherZone);
        var hull = ReadStripHull(curve, interval);
        if (hull.Length == 0 || !Array.TrueForAll(hull, point => other.Distance(point).Magnitude <= planeTolerance))
            return null;
        var firstVertex = edge.StartVertex is { } a ? owner.Body.GetVertex(a).Tolerance : 0;
        var lastVertex = edge.EndVertex is { } b ? owner.Body.GetVertex(b).Tolerance : 0;
        var endpointTolerance = (fromBoundary ? planeTolerance : tolerance) + Math.Max(firstVertex, lastVertex);
        if (!TryReadStripOffset(crossing, curve.Evaluate(interval.Min, SplineKnotSide.Right),
            curve.Evaluate(interval.Max, SplineKnotSide.Left), hull, tolerance, endpointTolerance, out var offset, out var slack))
            return null;
        foreach (var use in owner.Body.GetRadialEdgeUses(edgeId))
            if (use.Face == owner.Face && owner.Body.TryGetEdgeUseBinormal(use, edge.Interval.Midpoint, new(owner.Face, false), out var frame))
                return frame.Binormal.Dot(offset) < 0 ? new(offset, endpointTolerance + slack) : null;
        return null;
    }

    private static (PlanarStripSide Left, PlanarStripSide Right)? FindClosingStripSides(
        List<PlanarStripSide> first, List<PlanarStripSide> second, List<PlanarStripSide> between)
    {
        var all = first.Concat(second).Concat(between).ToArray();
        foreach (var a in first)
            if (IsInnermostStripSide(a, all))
                foreach (var b in second)
                    if (a.Offset.Dot(b.Offset) < 0 && IsInnermostStripSide(b, all))
                        return (a, b);
        return null;
    }

    private static bool IsInnermostStripSide(PlanarStripSide side, PlanarStripSide[] candidates)
    {
        var distance = side.Offset.Length;
        return !Array.Exists(candidates, candidate => candidate.Offset.Dot(side.Offset) > 0 && candidate.Offset.Length < distance);
    }

    internal static bool TryReadStripOffset(LineSegment3d crossing, Point3d a, Point3d b,
        ReadOnlySpan<RoundedVector3d> hull, double tolerance, double endpointTolerance, out Vector3d offset, out double slack)
    {
        offset = default;
        slack = 0;
        var origin = crossing.Start;
        if (hull.IsEmpty || !crossing.End.OffsetFrom(origin).TryGetLengthAndDirection(out var length, out var direction) ||
            !double.IsFinite(length))
            return false;
        var d0 = a.OffsetFrom(origin);
        var d1 = b.OffsetFrom(origin);
        var s0 = d0.Dot(direction);
        var s1 = d1.Dot(direction);
        var r0 = d0.Subtract(direction.Scale(s0));
        var r1 = d1.Subtract(direction.Scale(s1));
        var middle = r0.Scale(.5).Add(r1.Scale(.5));
        if (!(r0.Subtract(r1).Length <= tolerance && middle.Length > tolerance &&
            Math.Min(s0, s1) <= endpointTolerance && Math.Max(s0, s1) >= length - endpointTolerance))
            return false;
        foreach (var point in hull)
            if (!(StripOffsetDistance(origin, direction, middle, point) <= tolerance))
                return false;
        var ends = Math.Max(EndDistance(a), EndDistance(b));
        var along = Gamma(8) * (Math.Max(d0.Length, d1.Length) + length);
        slack = ((Interval)ends + along).High;
        if (!double.IsFinite(slack))
            return false;
        offset = middle;
        return true;

        double EndDistance(Point3d point) =>
            ((Interval)StripOffsetDistance(origin, direction, middle, new(point)) + 4 * Gamma(8) * point.OffsetFrom(default).Length).High;
    }

    private static double StripOffsetDistance(Point3d origin, Vector3d direction, Vector3d offset, RoundedVector3d point)
    {
        var relative = point - new RoundedVector3d(origin);
        var axis = new RoundedVector3d(direction);
        var perpendicular = relative - axis * relative.Dot(axis) - new RoundedVector3d(offset);
        return ((Interval)perpendicular.ScaledLength().High + 4 * Gamma(8) * relative.ScaledLength().High).High;
    }

    private readonly record struct PlanarStripSide(Vector3d Offset, double Reach);

    private readonly record struct StripDefinition(ICurve3d Curve, ParameterInterval Interval, ProtoEdgeSources Sources,
        PreparedFacePair Pair)
    {
        public Point3d PointAtStart() => Curve.Evaluate(Interval.Min, SplineKnotSide.Right);
        public Point3d PointAtEnd() => Curve.Evaluate(Interval.Max, SplineKnotSide.Left);
    }
}
