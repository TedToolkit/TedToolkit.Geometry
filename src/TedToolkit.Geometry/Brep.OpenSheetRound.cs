// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the open-sheet branch in blend/fillet_executive/session.rs and its WR-696 test.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryRoundOrthogonalOpenSheet(BrepEdgeId guide, double radius, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        cancellationToken.ThrowIfCancellationRequested();
        rounded = null;
        roundFace = default;
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (2, 7, 6, 2) ||
            _regions is not [{ IsExterior: true }] || _shells.Length != 1 || !_shells[0].WireEdges.IsEmpty ||
            _shells[0].Vertex.HasValue || !(Tolerance > 0 && double.IsFinite(Tolerance)))
            return false;

        try
        {
            var uses = GetRadialEdgeUses(guide);
            var selected = GetEdge(guide);
            if (uses is not [var a, var b] || a.Face == b.Face || !ReadOpenSheetLine(selected, out var start, out var end) ||
                !TryReadCardinalSheetAxis(GetVertex(start).Point, GetVertex(end).Point, out var axis, out var height))
                return false;

            var origin = GetVertex(start).Point;
            var terminal = GetVertex(end).Point;
            if (!TryReadOpenSheetSide(a.Face, guide, start, end, axis, height, out var first) ||
                !TryReadOpenSheetSide(b.Face, guide, start, end, axis, height, out var second) ||
                first.Outer == second.Outer || first.Away.Dot(second.Away) != 0 ||
                (a.IsUpper ^ GetFace(a.Face).FirstSideIsReversed) == (b.IsUpper ^ GetFace(b.Face).FirstSideIsReversed))
                return false;

            var clearance = 2 * Math.Max(Tolerance, tolerance);
            if (!(radius > clearance) ||
                ((RoundedInterval)radius).TightAdd(clearance).High >= Math.Min(first.Width, second.Width) ||
                height <= clearance ||
                !HasOpenSheetStockMetadata(start, end, first, second, tolerance, cancellationToken))
                return false;

            // The profile order comes from the existing primary face senses. Its two
            // contacts run towards the corner on the first wall and away on the second.
            if (axis.Cross(first.Away.Scale(-1)) != first.Normal)
                (first, second) = (second, first);
            if (axis.Cross(first.Away.Scale(-1)) != first.Normal || axis.Cross(second.Away) != second.Normal)
                return false;

            var maximumMagnitude = Math.Max(Math.Max(origin.MaximumMagnitude, terminal.MaximumMagnitude),
                Math.Max(GetVertex(first.OuterEnd).Point.MaximumMagnitude, GetVertex(second.OuterEnd).Point.MaximumMagnitude));
            if (CertifiedGeometry.Gamma(64) * Math.Max(maximumMagnitude, Math.Max(first.Width, second.Width)) > tolerance / 16)
                return false;

            var center = origin.Along(first.Away.Add(second.Away), radius);
            if (!Frame3d.TryCreateOrthonormal(center, second.Away.Scale(-1), first.Away.Scale(-1), out var frame))
                return false;
            var section = new CircularArc3d(new(frame, radius), 0, Math.PI / 2).ToBSplineCurve();
            var from = section.ControlPoints[0];
            var to = section.ControlPoints[^1];
            if (!FitsContact(from, first) || !FitsContact(to, second))
                return false;

            var firstOuter = GetVertex(first.OuterStart).Point;
            var secondOuter = GetVertex(second.OuterStart).Point;
            var candidate = BrepPrimitives.CreateLinearSweep([Line(firstOuter, from), section, Line(to, secondOuter)],
                axis, height, capEnds: false, tolerance: tolerance);
            if (KeepOpenSheetOuterRulings(candidate, first, second, tolerance, cancellationToken) is not { } held ||
                !held.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;

            rounded = held;
            roundFace = new(1); // The middle profile segment is the round.
            return true;

            bool FitsContact(Point3d point, OpenSheetSide side) =>
                point.OffsetFrom(origin).Dot(side.Normal) == 0 &&
                (new RoundedVector3d(point) - new RoundedVector3d(origin.Along(side.Away, radius))).ScaledLength().High <= tolerance / 16;

            static BSplineCurve Line(Point3d start, Point3d end) => new LineSegment3d(start, end).ToBSplineCurve();
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private readonly record struct OpenSheetSide(BrepEdgeId Outer, BrepVertexId OuterStart, BrepVertexId OuterEnd,
        Vector3d Away, Vector3d Normal, double Width);

    private bool TryReadOpenSheetSide(BrepFaceId faceId, BrepEdgeId guide, BrepVertexId start, BrepVertexId end,
        Vector3d axis, double height, out OpenSheetSide side, bool allowAttachedOuter = false)
    {
        side = default;
        var face = GetFace(faceId);
        if (face is not
            {
                Plane: null, Tolerance: 0, MassAttribute: null, SurfaceLabel: null, ProceduralBlend: null,
                ProceduralSweep: null, ScrewSweepDefinition: null, NativeScrewProvenance: null, DraftedSurface: null,
                Loops: [var loopId],
            } || face.ModeledDomain is { } domain && domain != face.NurbsForm.ActiveSurfaceBounds)
            return false;

        var loop = GetLoop(loopId);
        if (loop is not { Vertex: null, TrimCount: 4 } || loop.Edges.Length != 4)
            return false;

        var vertices = new HashSet<BrepVertexId>();
        BrepEdgeUse? opposite = null;
        foreach (var use in loop.Edges)
        {
            if (!ReadOpenSheetLine(GetEdge(use.Edge), out var from, out var to))
                return false;
            vertices.Add(from);
            vertices.Add(to);
            if (from != start && from != end && to != start && to != end)
            {
                if (opposite.HasValue)
                    return false;
                opposite = use;
            }
        }
        if (vertices.Count != 4 || !vertices.Contains(start) || !vertices.Contains(end) ||
            opposite is not { } outer ||
            !ReadOpenSheetLine(GetEdge(outer.Edge), out var outerStart, out var outerEnd))
            return false;
        var outerUses = GetRadialEdgeUses(outer.Edge);
        if (outerUses.Length != 1 && !(allowAttachedOuter && outerUses is [var firstUse, var secondUse] && firstUse.Face != secondUse.Face))
            return false;

        var boundary = new HashSet<(int, int)>
        {
            Unoriented(start, end), Unoriented(outerStart, outerEnd),
            Unoriented(start, outerStart), Unoriented(end, outerEnd),
        };
        foreach (var use in loop.Edges)
        {
            var edge = GetEdge(use.Edge);
            if (!boundary.Remove(Unoriented(edge.StartVertex!.Value, edge.EndVertex!.Value)))
                return false;
        }

        var first = GetVertex(outerStart).Point;
        var last = GetVertex(outerEnd).Point;
        var origin = GetVertex(start).Point;
        var terminal = GetVertex(end).Point;
        if (origin.Along(axis, height) != terminal || first.Along(axis, height) != last ||
            !TryReadCardinalSheetAxis(origin, first, out var away, out var width) || away.Dot(axis) != 0 ||
            terminal.Along(away, width) != last || face.Surface is not { DegreeU: 1, DegreeV: 1, Weights.IsEmpty: true,
                ControlPoints: [var p00, var p01, var p10, var p11] } ||
            !vertices.Select(id => GetVertex(id).Point).ToHashSet().SetEquals([p00, p01, p10, p11]) ||
            p01.Along(p10.OffsetFrom(p00), 1) != p11 ||
            !p10.OffsetFrom(p00).Cross(p01.OffsetFrom(p00)).TryNormalizeDirection(out var normal))
            return false;

        side = new(outer.Edge, outerStart, outerEnd, away, face.FirstSideIsReversed ? normal.Scale(-1) : normal, width);
        return true;
    }

    private static (int, int) Unoriented(BrepVertexId first, BrepVertexId last) =>
        (Math.Min(first.Index, last.Index), Math.Max(first.Index, last.Index));

    private bool HasOpenSheetStockMetadata(BrepVertexId start, BrepVertexId end, OpenSheetSide first, OpenSheetSide second,
        double tolerance, CancellationToken cancellationToken)
    {
        if (GetVertex(start) is not { MassAttribute: null, Tolerance: 0 } ||
            GetVertex(end) is not { MassAttribute: null, Tolerance: 0 })
            return false;
        for (var i = 0; i < _edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (id != first.Outer && id != second.Outer &&
                (_edges[i] is not { MassAttribute: null, Tolerance: 0, CurveLabel: null, IsNativeBareLine: null, RayTraversalIsReversed: false } ||
                    GetRadialEdgeUses(id).Length == 0))
                return false;
            if (!TryBoundEdgeTrimGap(id, tolerance, out _, cancellationToken))
                return false;
        }
        return CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid;
    }

    private Brep? KeepOpenSheetOuterRulings(Brep candidate, OpenSheetSide first, OpenSheetSide second, double tolerance,
        CancellationToken cancellationToken)
    {
        if ((candidate._faces.Length, candidate._edges.Length, candidate._vertices.Length, candidate._loops.Length) != (3, 10, 8, 3) ||
            candidate.GetMaterialCensus() != (0, 0))
            return null;

        var edges = (BrepEdge[])candidate._edges.Clone();
        var vertices = (BrepVertex[])candidate._vertices.Clone();
        if (!Restore(first, new(0), out var firstEdge) || !Restore(second, new(2), out var secondEdge) || firstEdge == secondEdge)
            return null;
        var held = new Brep(vertices, edges, candidate._loops, candidate._faces, candidate._shells, candidate._regions,
            candidate._authoredRadialUses, tolerance: Tolerance);
        return held.TryBoundEdgeTrimGap(firstEdge, tolerance, out _, cancellationToken) &&
            held.TryBoundEdgeTrimGap(secondEdge, tolerance, out _, cancellationToken) ? held : null;

        bool Restore(OpenSheetSide side, BrepFaceId owner, out BrepEdgeId id)
        {
            id = default;
            var source = GetEdge(side.Outer);
            var start = GetVertex(side.OuterStart);
            var end = GetVertex(side.OuterEnd);
            var found = false;
            for (var i = 0; i < edges.Length; i++)
            {
                if (!candidate.ReadOpenSheetLine(edges[i], out var from, out var to) ||
                    vertices[from.Index].Point != start.Point || vertices[to.Index].Point != end.Point)
                    continue;
                var edge = new BrepEdgeId(i);
                if (found || source.Interval != edges[i].Interval || candidate.GetRadialEdgeUses(edge) is not [var use] ||
                    use.Face != owner)
                    return false;

                found = true;
                id = edge;
                // These generated pcurves have the same intrinsic direction and unit
                // interval. The retained model curves and vertex data stay intact.
                vertices[from.Index] = start;
                vertices[to.Index] = end;
                edges[i] = source with { StartVertex = from, EndVertex = to };
            }
            return found;
        }
    }

    private bool ReadOpenSheetLine(BrepEdge edge, out BrepVertexId from, out BrepVertexId to)
    {
        from = default;
        to = default;
        if (edge.Interval is not { Min: 0, Max: 1 } || edge.StartVertex is not { } start ||
            edge.EndVertex is not { } end || start == end)
            return false;
        var first = GetVertex(start).Point;
        var last = GetVertex(end).Point;
        if (first == last || !(edge.Curve switch
            {
                LineSegment3d segment => segment.Start == first && segment.End == last,
                BSplineCurve { Degree: 1, DomainStart: 0, DomainEnd: 1, Weights.IsEmpty: true,
                    ControlPoints: [var a, var b] } => a == first && b == last,
                _ => false,
            }))
            return false;
        from = start;
        to = end;
        return true;
    }

    private static bool TryReadCardinalSheetAxis(Point3d first, Point3d last, out Vector3d axis, out double length)
    {
        axis = default;
        var offset = last.OffsetFrom(first);
        length = Math.Max(Math.Abs(offset.X), Math.Max(Math.Abs(offset.Y), Math.Abs(offset.Z)));
        if (!(length > 0 && double.IsFinite(length)) ||
            (offset.X == 0 ? 0 : 1) + (offset.Y == 0 ? 0 : 1) + (offset.Z == 0 ? 0 : 1) != 1)
            return false;
        axis = new(Math.Sign(offset.X), Math.Sign(offset.Y), Math.Sign(offset.Z));
        return true;
    }
}
