// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar disjoint-shell path in boolean/apart.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal static Brep? TryUnionSeparatedShells(Brep first, Brep second, double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (first._regions.Length < 3 || second._regions.Length < 3 || first.Tolerance != tolerance || second.Tolerance != tolerance ||
            !first.IsManifoldSolid || !second.IsManifoldSolid)
            return null;

        var margin = 2 * tolerance;
        if (!(margin > 0 && double.IsFinite(margin)))
            return null;

        var boxes = new List<Bounds3d>();
        if (!first.TryCollectSeparatedShellBoxes(boxes, cancellationToken) || !second.TryCollectSeparatedShellBoxes(boxes, cancellationToken))
            return null;

        // Requiring separation within each operand also excludes shells that would need the native self-contact preparation.
        boxes.Sort(static (a, b) => a.Min.X.CompareTo(b.Min.X));
        for (var i = 0; i < boxes.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = boxes[i];
            for (var j = i + 1; j < boxes.Count; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var b = boxes[j];
                if (Separates(a.Max.X, b.Min.X))
                    break;
                if (!Separates(a.Max.Y, b.Min.Y) && !Separates(b.Max.Y, a.Min.Y) &&
                    !Separates(a.Max.Z, b.Min.Z) && !Separates(b.Max.Z, a.Min.Z))
                    return null;
            }
        }

        return BrepStitcher.Compose([first, second], preserveRadialOrder: true);

        bool Separates(double high, double low) => Math.BitIncrement(high + margin) < low;
    }

    private bool TryCollectSeparatedShellBoxes(List<Bounds3d> boxes, CancellationToken cancellationToken)
    {
        if (CheckTopology(cancellationToken).Length != 0)
            return false;

        var covered = new HashSet<BrepFaceId>();
        foreach (var region in _regions)
        {
            if (region.IsExterior)
                continue;
            if (region.IsVoid || region.Shells.Length != 1)
                return false;

            var shell = GetShell(region.Shells[0]);
            if (shell.Faces.Length < 4 || !shell.WireEdges.IsEmpty || shell.Vertex.HasValue)
                return false;
            var bounds = Bounds3d.Empty;
            var vertices = new HashSet<BrepVertexId>();
            var supports = new List<(Point3d Origin, Vector3d Outward)>();
            foreach (var side in shell.Faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = GetFace(side.Face);
                if (!covered.Add(side.Face) || face.Plane is not { } plane ||
                    !TryReadSeparatedShellFaceBox(face, plane, vertices, out var faceBox))
                    return false;

                var normal = plane.AxisU.Cross(plane.AxisV);
                if (!normal.TryNormalizeDirection(out var unit))
                    return false;
                supports.Add((plane.Origin, side.IsReversed ? unit : unit.Scale(-1)));
                bounds = bounds.Union(faceBox);
            }

            // General shell validation also connects faces that share only a vertex.
            if (!HasEdgeConnectedSeparatedShell(shell, cancellationToken))
                return false;

            // This slice admits a single outward convex shell per region, with no cavity, slits or backtracking loops.
            foreach (var (origin, outward) in supports)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var holdsInterior = false;
                foreach (var id in vertices)
                {
                    var distance = outward.Dot(GetVertex(id).Point.OffsetFrom(origin));
                    if (!double.IsFinite(distance) || distance > Tolerance)
                        return false;
                    holdsInterior |= distance < -Tolerance;
                }
                if (!holdsInterior)
                    return false;
            }

            boxes.Add(bounds);
        }

        return covered.Count == _faces.Length;
    }

    private bool HasEdgeConnectedSeparatedShell(BrepShell shell, CancellationToken cancellationToken)
    {
        var pending = new Stack<BrepFaceId>();
        var unvisited = new HashSet<BrepFaceId>();
        var seed = shell.Faces[0].Face;
        pending.Push(seed);
        foreach (var use in shell.Faces[1..])
            unvisited.Add(use.Face);

        while (pending.TryPop(out var face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var edge in GetLoop(GetFace(face).Loops[0]).Edges)
                foreach (var adjacent in GetRadialEdgeUses(edge.Edge))
                    if (unvisited.Remove(adjacent.Face))
                        pending.Push(adjacent.Face);
        }
        return unvisited.Count == 0;
    }

    private bool TryReadSeparatedShellFaceBox(BrepFace face, PlanarSurface3d plane, HashSet<BrepVertexId> vertices, out Bounds3d box)
    {
        box = default;
        if (face.SurfaceLabel is not null || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
            face.DraftedSurface is not null || face.ScrewSweepDefinition is not null || face.Loops.Length != 1)
            return false;
        var loop = GetLoop(face.Loops[0]);
        if (loop.TrimCount < 3)
            return false;

        var boundary = Bounds3d.Empty;
        var chart = Bounds2d.Empty;
        var starts = new Point3d[loop.TrimCount];
        var distinct = new HashSet<Point3d>();
        Point3d previous = default;
        var faceTolerance = Math.Max(face.Tolerance, Tolerance);
        var tolerance = faceTolerance;
        try
        {
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge is not { } edgeId || trim.ParameterCurve is not LineSegment3d uv ||
                    uv.Start.Z != 0 || uv.End.Z != 0 || !uv.Start.IsFinite || !uv.End.IsFinite)
                    return false;
                var edge = GetEdge(edgeId);
                if (edge.Curve is not LineSegment3d line || edge.CurveLabel is not null || edge.Interval != new ParameterInterval(0, 1) ||
                    edge.StartVertex is not { } a || edge.EndVertex is not { } b || a == b || line.Start == line.End)
                    return false;
                var start = GetVertex(a);
                var end = GetVertex(b);
                if (start.Point != line.Start || end.Point != line.End)
                    return false;

                var localTolerance = Math.Max(faceTolerance, Math.Max(edge.Tolerance, Math.Max(start.Tolerance, end.Tolerance)));
                if (!(plane.Evaluate(uv.Start.X, uv.Start.Y).OffsetFrom(line.Start).Length <= localTolerance &&
                      plane.Evaluate(uv.End.X, uv.End.Y).OffsetFrom(line.End).Length <= localTolerance))
                    return false;
                tolerance = Math.Max(tolerance, localTolerance);
                vertices.Add(a);
                vertices.Add(b);
                boundary = boundary.Include(line.Start).Include(line.End);

                var (from, to) = trim.IsReversed ? (uv.End, uv.Start) : (uv.Start, uv.End);
                if (from == to || !distinct.Add(from) || (i > 0 && from != previous))
                    return false;
                starts[i] = from;
                previous = to;
                chart = chart.Include(new(from.X, from.Y));
            }
            if (previous != starts[0])
                return false;

            for (var i = 0; i < starts.Length; i++)
            {
                var next = (i + 1) % starts.Length;
                var direction = starts[next].OffsetFrom(starts[i]);
                for (var j = 0; j < starts.Length; j++)
                    if (j != i && j != next && !(direction.Cross(starts[j].OffsetFrom(starts[i])).Z > 0))
                        return false;
            }

            if (!new BrepFaceSurface3d(face).TryGetCertifiedPieceBounds(chart, out var faceBounds))
                return false;
            boundary = boundary.Union(faceBounds);
            var padding = new RoundedInterval(-2 * tolerance, 2 * tolerance);
            return CertifiedSplinePieceBounds.TryMakeBounds(
                new RoundedInterval(boundary.Min.X, boundary.Max.X) + padding,
                new RoundedInterval(boundary.Min.Y, boundary.Max.Y) + padding,
                new RoundedInterval(boundary.Min.Z, boundary.Max.Z) + padding, out box);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
