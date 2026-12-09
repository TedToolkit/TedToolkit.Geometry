// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts crossing_loops.rs for cap loops on prisms with straight polygon sides and circular bores.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record HoledOffsetPrism(Frame3d Frame, PrismGeometry Geometry);
    private sealed record OffsetPrismHole(Point2d Center, double Radius, double[] Seams);

    private HoledOffsetPrism? ReadHoledOffsetPrism(CancellationToken cancellationToken)
    {
        if (!_faces.Any(face => face.Loops.Length > 1) || !CanReadPrismTopology() ||
            GetPrismOrigin() is not { } origin || GetEdgeVertexBoxSize() is not { } size)
            return null;
        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (face.Loops.Length <= 1)
                continue;
            try
            {
                if (!TryGetPrismPlane(face, out var capFrame, out _) ||
                    !Frame3d.TryReadOrthonormalAxes(origin, capFrame.XAxis, capFrame.YAxis, out var frame) ||
                    ReadPrismGeometry(frame, size, size * 1e-10, cancellationToken) is not { } geometry ||
                    geometry.Region.Holes.IsDefaultOrEmpty || geometry.Region.Outer.Segments.Any(segment => segment is not ProfileLine) ||
                    geometry.Region.Holes.Any(loop => PrismCircle(loop.Segments.AsSpan(), geometry.Corridor) is null))
                    continue;
                return new(frame, geometry);
            }
            catch (Exception error) when (IsPrismRefusal(error))
            {
                // A face with holes need not be either cap of a uniform prism.
            }
        }
        return null;
    }

    private Brep? TryShellHoledOffsetPrism(bool[] open, double distance, double tolerance, CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (ReadHoledOffsetPrism(cancellationToken) is not { } prism)
            return null;
        var g = prism.Geometry;
        var bottom = open[g.LowerFace.Index];
        var top = open[g.UpperFace.Index];
        var openCount = open.Count(option => option);
        if (openCount != (bottom ? 1 : 0) + (top ? 1 : 0))
            return openCount == 1
                ? TryShellPrismCylinderOpening(prism, new(Array.IndexOf(open, true)), distance, tolerance, cancellationToken, lineage)
                : null;
        if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new ArgumentException("The shell requires a valid outward solid.");
        var innerOrigins = lineage is null ? null : new SupportOffsetLineage();
        var cavity = BuildHoledPrismInset(prism, distance, bottom, top, tolerance, cancellationToken, innerOrigins);
        if (bottom || top)
            return AssemblePrismCapOpenings(prism.Geometry, prism.Frame, cavity, bottom, top, tolerance, cancellationToken, innerOrigins, lineage);
        var outer = Enumerable.Range(0, _faces.Length).Select(i => ReadOutwardFaceUse(new(i))).ToArray();
        return InstallFootprintCavities(outer, [(cavity, innerOrigins)], tolerance, cancellationToken, lineage);
    }

    private Brep BuildHoledPrismInset(HoledOffsetPrism source, double distance, bool openBottom, bool openTop,
        double tolerance, CancellationToken cancellationToken, SupportOffsetLineage? lineage = null)
    {
        var g = source.Geometry;
        var lower = openBottom ? g.Lower : g.Lower + distance;
        var upper = openTop ? g.Upper : g.Upper - distance;
        if (!openBottom && lower == g.Lower || !openTop && upper == g.Upper)
            throw new ArithmeticException("The inset is below the resolution of the prism cap levels.");
        if (!(upper - lower > tolerance))
            throw new InvalidOperationException("The displaced prism caps cross or meet.");
        var outline = InsetPrismOutline(g.Region.Outer, distance, tolerance, cancellationToken);
        var holes = new List<OffsetPrismHole>();
        var upperCap = GetFace(g.UpperFace);
        foreach (var boundary in g.Region.Holes)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (center, radius) = PrismCircle(boundary.Segments.AsSpan(), g.Corridor)!.Value;
            var expanded = radius + distance;
            CheckOffsetWallContact(outline, center, expanded, tolerance);
            foreach (var other in holes)
            {
                if (Math.Abs(center.DistanceTo(other.Center) - expanded - other.Radius) <= tolerance)
                    throw new BrepOffsetWallsTouchException();
            }
            var seams = GetLoop(upperCap.Loops[holes.Count + 1]).Edges.ToArray().Select(use =>
            {
                var vertex = GetEdge(use.Edge).StartVertex!.Value;
                var point = source.Frame.ToLocal(GetVertex(vertex).Point);
                return Math.Atan2(point.Y - center.Y, point.X - center.X);
            }).Distinct().ToArray();
            holes.Add(new(center, expanded, seams));
        }
        var disks = holes.Select(hole => new PlanarProfileRegion(new([new ProfileArc(hole.Center, hole.Radius, hole.Seams[0], Math.Tau)]), [])).ToArray();
        var zone = Math.Clamp(Math.Min(tolerance / 16, 1e-7), 1e-9, 1);
        // Select the cap material between the displaced support lines and the expanded holes.
        // Exact planar intersections split both curves at a crossing and preserve entire uncut holes.
        var profiles = PlanarProfileBoolean.Combine([new(outline, [])], disks, PlanarBooleanOperation.Difference, zone, cancellationToken);
        if (profiles.Length != 1)
            throw new InvalidOperationException("The displaced boundaries do not enclose one connected prismatic region.");
        var material = profiles[0];
        var normalized = new PlanarProfileRegion(CoalescePrismOffsetArcs(material.Outer, holes, zone),
            [.. material.Holes.Select(loop => CoalescePrismOffsetArcs(loop, holes, zone))]);
        var cavity = BrepPrimitives.CreateProfilePrism(normalized, source.Frame, lower, upper, zone, tolerance).WithTolerance(tolerance);
        if (lineage is not null || _faces.Any(face => face.MassAttribute.HasValue))
            ReadHoledPrismInsetLineage(source, cavity, lower, upper, distance, tolerance, cancellationToken, lineage);
        return cavity;
    }

    private static PlanarProfileLoop CoalescePrismOffsetArcs(PlanarProfileLoop loop, List<OffsetPrismHole> holes, double tolerance)
    {
        if (PrismCircle(loop.Segments.AsSpan(), tolerance) is { } circle &&
            holes.Find(hole => hole.Center.DistanceTo(circle.Center) <= tolerance && Math.Abs(hole.Radius - circle.Radius) <= tolerance) is
                { Seams.Length: 1 } full)
            return new([new ProfileArc(full.Center, full.Radius, full.Seams[0], -Math.Tau)]);
        var pieces = new List<PlanarProfileSegment>();
        foreach (var segment in loop.Segments)
        {
            if (pieces.Count > 0 && Join(pieces[^1], segment) is { } merged)
                pieces[^1] = merged;
            else
                pieces.Add(segment);
        }
        if (pieces.Count > 1 && Join(pieces[^1], pieces[0]) is { } around)
        {
            pieces[0] = around;
            pieces.RemoveAt(pieces.Count - 1);
        }
        return new([.. pieces.SelectMany(SplitAtSourceSeams)]);

        IEnumerable<PlanarProfileSegment> SplitAtSourceSeams(PlanarProfileSegment segment)
        {
            if (segment is not ProfileArc arc || holes.Find(hole => arc.Center.DistanceTo(hole.Center) <= tolerance &&
                Math.Abs(arc.Radius - hole.Radius) <= tolerance) is not { } hole)
            {
                yield return segment;
                yield break;
            }
            var sign = Math.Sign(arc.SweepRadians);
            var length = Math.Abs(arc.SweepRadians);
            var epsilon = tolerance / arc.Radius;
            var before = 0d;
            foreach (var end in hole.Seams.Select(seam => WrapPrismAngle((seam - arc.StartAngleRadians) * sign))
                         .Where(at => epsilon < at && at < length - epsilon).Order().Append(length))
            {
                if (end - before <= epsilon)
                    continue;
                yield return arc with { StartAngleRadians = arc.StartAngleRadians + sign * before, SweepRadians = sign * (end - before) };
                before = end;
            }
        }

        ProfileArc? Join(PlanarProfileSegment left, PlanarProfileSegment right)
        {
            if (left is not ProfileArc a || right is not ProfileArc b || a.SweepRadians * b.SweepRadians <= 0 ||
                a.End.DistanceTo(b.Start) > tolerance || a.Center.DistanceTo(b.Center) > tolerance ||
                Math.Abs(a.Radius - b.Radius) > tolerance)
                return null;
            var carrier = holes.Find(hole => a.Center.DistanceTo(hole.Center) <= tolerance && Math.Abs(a.Radius - hole.Radius) <= tolerance);
            if (carrier is null || carrier.Seams.Any(seam => a.PointAtAngle(seam).DistanceTo(b.Start) <= tolerance))
                return null;
            // The planar arrangement cuts full circles for traversal. The original hole seam
            // remains an edge boundary while a cut with no source seam can be removed.
            var joined = a.SweepRadians + b.SweepRadians;
            return Math.Abs(joined) <= Math.Tau + tolerance / a.Radius ?
                a with { SweepRadians = Math.CopySign(Math.Min(Math.Tau, Math.Abs(joined)), joined) } : null;
        }
    }

    private static double WrapPrismAngle(double angle)
    {
        var turn = angle % Math.Tau;
        return turn < 0 ? turn + Math.Tau : turn;
    }

    private static PlanarProfileLoop InsetPrismOutline(PlanarProfileLoop outline, double distance, double tolerance,
        CancellationToken cancellationToken, int stationarySide = -1)
    {
        var shifted = new PlanarSegment[outline.Segments.Length];
        for (var i = 0; i < shifted.Length; i++)
        {
            var original = outline.Segments[i];
            var segment = new PlanarSegment(original.Start, original.End);
            var direction = segment.Direction;
            var length = segment.Length;
            if (!(length > tolerance))
                throw new InvalidOperationException("The source prism has a collapsed polygon side.");
            var inward = new Vector2d(-direction.Y / length, direction.X / length);
            var move = i == stationarySide ? 0 : distance;
            shifted[i] = new(segment.Start.Along(inward, move), segment.End.Along(inward, move));
        }

        var vertices = new Point2d[shifted.Length];
        for (var i = 0; i < shifted.Length; i++)
        {
            var previous = shifted[(i + shifted.Length - 1) % shifted.Length];
            var current = shifted[i];
            var a = previous.Direction;
            var b = current.Direction;
            var determinant = PlanarSegment.Cross(a, b);
            if (Math.Abs(determinant) <= 1e-13 * previous.Length * current.Length)
            {
                if (previous.End.DistanceTo(current.Start) > tolerance || PlanarSegment.Dot(a, b) <= 0)
                    throw new NotSupportedException("The offset polygon has an unresolved parallel corner.");
                vertices[i] = current.Start;
            }
            else
                vertices[i] = previous.At(PlanarSegment.Cross(PlanarSegment.Offset(current.Start, previous.Start), b) / determinant);
        }

        var inset = new PlanarProfileSegment[vertices.Length];
        for (var i = 0; i < inset.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var start = vertices[i];
            var end = vertices[(i + 1) % inset.Length];
            if (!(PlanarSegment.Dot(PlanarSegment.Offset(end, start), shifted[i].Direction) > tolerance * shifted[i].Length))
                throw new InvalidOperationException("An offset polygon side collapses or reverses direction.");
            inset[i] = new ProfileLine(start, end);
        }
        return new([.. inset]);
    }

    private static void CheckOffsetWallContact(PlanarProfileLoop outline, Point2d center, double radius, double tolerance)
    {
        foreach (var edge in outline.Segments)
        {
            var segment = new PlanarSegment(edge.Start, edge.End);
            var tangent = segment.Direction;
            var fraction = PlanarSegment.Dot(PlanarSegment.Offset(center, edge.Start), tangent) / (segment.Length * segment.Length);
            var gap = segment.At(Math.Clamp(fraction, 0, 1)).DistanceTo(center) - radius;
            if (Math.Abs(gap) <= tolerance)
                throw new BrepOffsetWallsTouchException(IsExactInteriorTangent(segment, center, radius) ? BrepOffsetWallContact.Touch : null);
        }

        static bool IsExactInteriorTangent(PlanarSegment segment, Point2d center, double radius)
        {
            var start = segment.Start;
            var end = segment.End;
            if (start.X == end.X)
                return ProvesContact(start.Y, end.Y, center.Y, center.X, start.X, radius);
            return start.Y == end.Y && ProvesContact(start.X, end.X, center.X, center.Y, start.Y, radius);
        }

        static bool ProvesContact(double start, double end, double station, double center, double level, double radius)
        {
            if (!(Math.Min(start, end) < station && station < Math.Max(start, end)))
                return false;
            var (separation, residual) = FloatingPointExpansion.AddWithResidual(center, -level);
            return residual == 0 && Math.Abs(separation) == radius;
        }
    }
}
