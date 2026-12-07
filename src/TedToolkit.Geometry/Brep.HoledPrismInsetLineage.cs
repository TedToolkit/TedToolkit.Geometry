// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset face/edge notifications and cut boundary ownership in crossing_loops.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private void ReadHoledPrismInsetLineage(HoledOffsetPrism prism, Brep result, double lower, double upper,
        double distance, double tolerance, CancellationToken cancellationToken, SupportOffsetLineage? lineage)
    {
        var frame = prism.Frame;
        var geometry = prism.Geometry;
        var epsilon = Math.Min(tolerance / 8, geometry.Corridor / 4);
        var reader = new PlanarProfileEdgeReader(frame, tolerance);
        var faces = new HashSet<int>?[result._faces.Length];
        var edges = new int[result._edges.Length][];
        var capEdges = new HashSet<BrepEdgeId>();
        ReadCap(geometry.UpperFace, geometry.Upper, upper, distance);
        ReadCap(geometry.LowerFace, geometry.Lower, lower, -distance);
        var faceOrigins = Array.ConvertAll(faces, ids => ids?.Order().ToArray() ??
            throw new NotSupportedException("An inset wall has no matched prismatic support."));
        for (var i = 0; i < result._faces.Length; i++)
        {
            var mass = GetFace(new(faceOrigins[i][0])).MassAttribute;
            if (mass.HasValue && faceOrigins[i].All(origin => GetFace(new(origin)).MassAttribute == mass))
                result._faces[i] = result._faces[i].WithMassAttribute(mass);
        }
        if (lineage is null)
            return;

        var rails = new List<(int Index, int First, int Second)>();
        for (var i = 0; i < _edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (capEdges.Contains(id))
                continue;
            var uses = GetRadialEdgeUses(id);
            if (uses.Length == 2)
                rails.Add((i, uses[0].Face.Index, uses[1].Face.Index));
        }
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (edges[i] is not null)
                continue;
            var use = result.GetRadialEdgeUses(new(i));
            var left = faceOrigins[use[0].Face.Index];
            var right = faceOrigins[use[1].Face.Index];
            var point = Project(result.GetVertex(result._edges[i].StartVertex!.Value).Point);
            edges[i] = [.. rails.Where(rail => rail.First == rail.Second
                ? left.Contains(rail.First) && right.Contains(rail.First) && SharesCylinderSeam(rail.Index, point)
                : left.Contains(rail.First) && right.Contains(rail.Second) || left.Contains(rail.Second) && right.Contains(rail.First))
                .Select(rail => rail.Index)];
        }
        lineage.Set(faceOrigins, edges);

        void ReadCap(BrepFaceId original, double level, double movedLevel, double signedDistance)
        {
            var moved = result.FindHoledPrismCap(frame, movedLevel, epsilon);
            var input = ReadPrismCap(new(ReadOutwardFaceUse(original), level), reader, epsilon, cancellationToken);
            var output = result.ReadPrismCap(new(result.ReadOutwardFaceUse(moved), movedLevel), reader, epsilon, cancellationToken);
            if (input is null || output is null)
                throw new NotSupportedException("The prismatic rim could not be read for its source correspondence.");
            faces[moved.Index] = [original.Index];
            var supports = input.Edges.ToDictionary(pair => pair.Key, pair => MergeRimSpans(pair.Value));
            capEdges.UnionWith(supports.Keys);
            foreach (var (id, segments) in output.Edges)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var segment = MergeRimSpans(segments);
                var matched = supports.Where(candidate => MatchesOffsetRim(candidate.Value, segment, distance, signedDistance, epsilon)).ToArray();
                if (matched.Length > 1 && segment is ProfileLine line)
                    matched = matched.Where(candidate => OverlapsOldSide(candidate.Value, line, epsilon)).ToArray();
                if (matched.Length == 0)
                    throw new NotSupportedException("An inset rim has no source side or hole span.");
                edges[id.Index] = [.. matched.Select(candidate => candidate.Key.Index).Order()];
                var wall = OtherRimFace(result, id, moved);
                var origins = faces[wall.Index] ??= [];
                foreach (var (old, _) in matched)
                    origins.Add(OtherRimFace(this, old, original).Index);
            }
        }

        bool SharesCylinderSeam(int rail, Point2d point)
        {
            var original = Project(GetVertex(_edges[rail].StartVertex!.Value).Point);
            foreach (var hole in geometry.Region.Holes)
            {
                var (center, radius) = PrismCircle(hole.Segments.AsSpan(), epsilon)!.Value;
                var a = original.OffsetFrom(center);
                var b = point.OffsetFrom(center);
                if (Math.Abs(a.Length - radius) <= epsilon && Math.Abs(b.Length - radius - distance) <= epsilon &&
                    a.Dot(b) > 0 && Math.Abs(a.Cross(b)) <= epsilon * (a.Length + b.Length))
                    return true;
            }
            return false;
        }

        Point2d Project(Point3d point)
        {
            var local = frame.ToLocal(point);
            return new(local.X, local.Y);
        }
    }

    private static BrepFaceId OtherRimFace(Brep body, BrepEdgeId edge, BrepFaceId cap)
    {
        var uses = body.GetRadialEdgeUses(edge);
        return uses[0].Face == cap ? uses[1].Face : uses[0].Face;
    }

    private static PlanarProfileSegment MergeRimSpans(PlanarProfileSegment[] spans)
    {
        if (spans.Length == 1)
            return spans[0];
        if (spans[0] is ProfileArc arc && spans.All(span => span is ProfileArc))
            return arc with { SweepRadians = spans.Cast<ProfileArc>().Sum(span => span.SweepRadians) };
        if (spans.All(span => span is ProfileLine))
            return new ProfileLine(spans[0].Start, spans[^1].End);
        throw new NotSupportedException("A prismatic rim uses incompatible segment types.");
    }

    private static bool MatchesOffsetRim(PlanarProfileSegment original, PlanarProfileSegment moved,
        double distance, double signedDistance, double epsilon)
    {
        if (original is ProfileLine a && moved is ProfileLine b)
        {
            var direction = a.End.OffsetFrom(a.Start);
            var length = direction.Length;
            return Math.Abs(direction.Cross(b.Start.OffsetFrom(a.Start)) / length - signedDistance) <= epsilon &&
                Math.Abs(direction.Cross(b.End.OffsetFrom(a.Start)) / length - signedDistance) <= epsilon;
        }
        if (original is not ProfileArc first || moved is not ProfileArc second || first.Center.DistanceTo(second.Center) > epsilon ||
            Math.Abs(first.Radius + distance - second.Radius) > epsilon)
            return false;
        var angular = epsilon / second.Radius;
        var width = Math.Abs(first.SweepRadians);
        if (width >= Math.Tau - angular)
            return true;
        if (first.SweepRadians * second.SweepRadians < 0)
            second = (ProfileArc)second.Reverse();
        var offset = WrapPrismAngle((second.StartAngleRadians - first.StartAngleRadians) * Math.Sign(first.SweepRadians));
        if (offset >= Math.Tau - angular)
            offset = 0;
        return offset + Math.Abs(second.SweepRadians) <= width + angular;
    }

    private static bool OverlapsOldSide(PlanarProfileSegment old, ProfileLine line, double epsilon)
    {
        var direction = old.End.OffsetFrom(old.Start);
        var length = direction.Length;
        var a = direction.Dot(line.Start.OffsetFrom(old.Start)) / length;
        var b = direction.Dot(line.End.OffsetFrom(old.Start)) / length;
        return Math.Min(Math.Max(a, b), length) - Math.Max(Math.Min(a, b), 0) > epsilon;
    }
}
