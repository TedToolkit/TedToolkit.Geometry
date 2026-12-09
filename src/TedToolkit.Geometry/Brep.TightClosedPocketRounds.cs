// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the four-corner concave pocket of solidcore/tests/issue_2403_chain_over_end_curve.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static readonly int[][] TightClosedPocketExteriorCycles =
    [[0, 3, 2, 1], [0, 4, 7, 3], [3, 7, 6, 2], [1, 2, 6, 5], [0, 1, 5, 4], [4, 5, 6, 7]];

    private sealed record TightClosedPocketStock(Frame3d Frame, TightClosedPocketDimensions Dimensions, double Resolution,
        Point3d[] Sites, BrepFaceId[] Faces, BrepVertexId[] Vertices, Dictionary<(int, int), BrepEdgeId> Edges,
        double DiagnosticRimLiftBound);

    internal Brep? TryRoundTightClosedPocket(ReadOnlySpan<BrepEdgeRound> rounds, double tolerance,
        CancellationToken cancellationToken)
    {
        if (ReadClosedPocketSelection(rounds) is not { } selection)
            return null;

        var radius = rounds[0].Radius;
        var stock = ReadTightClosedPocket(selection, radius, tolerance, cancellationToken);
        if (stock is null || !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;

        Span<bool> reversedTopArcs = stackalloc bool[4];
        for (var i = 0; i < reversedTopArcs.Length; i++)
        {
            var start = 9 + 2 * i;
            var end = 8 + (2 * i + 2) % 8;
            var edge = _edges[stock.Edges[TightPocketEdgeKey(start, end)].Index];
            reversedTopArcs[i] = edge.StartVertex != stock.Vertices[start];
        }
        var result = BrepPrimitives.CreateTightClosedPocket(stock.Dimensions, radius, Tolerance, reversedTopArcs)
            .Transform(Transform3d.FromFrame(stock.Frame), preserveTolerances: true);
        if ((result.Faces.Length, result.Edges.Length, result.Vertices.Length) != (23, 48, 28) ||
            !TransferTightClosedPocketMetadata(stock, radius, result))
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        return result.IsManifoldSolid && result.GetMaterialCensus() == (1, 0) &&
            result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ? result : null;
    }

    // Native concave pocket rails lie one radius above the floor. If a held planar wall
    // ends before that height, a material-adding floor round has no rail on that wall.
    internal bool TryReadClosedPocketWallLimit(ReadOnlySpan<BrepEdgeRound> rounds, double tolerance,
        CancellationToken cancellationToken, out (BrepFaceId Floor, BrepFaceId Wall, BrepFaceId Opening, double Height) limit)
    {
        limit = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (ReadClosedPocketSelection(rounds) is not { } selection ||
            ReadTightClosedPocket(selection, null, tolerance, cancellationToken) is not { } stock)
            return false;

        var radius = rounds[0].Radius;
        var dimensions = stock.Dimensions;
        var clearance = ((RoundedInterval)Tolerance).TightAdd(((RoundedInterval)stock.Resolution).TightMultiply(16))
            .TightAdd(stock.DiagnosticRimLiftBound);
        var floorWidth = ((RoundedInterval)dimensions.Right).TightSubtract(dimensions.Left);
        var floorLength = ((RoundedInterval)dimensions.Back).TightSubtract(dimensions.Front);
        var diameter = ((RoundedInterval)radius).TightMultiply(2);
        // Exclude the separate circular collapse and opposing band events.
        if (!(radius > 0 && radius < ((RoundedInterval)dimensions.CornerRadius).TightSubtract(clearance).Low &&
            diameter.High < floorWidth.TightSubtract(clearance).Low && diameter.High < floorLength.TightSubtract(clearance).Low))
            return false;

        var along = stock.Frame.ZAxis;
        var axis = Math.Abs(along.X) == 1 && along.Y == 0 && along.Z == 0 ? 0 :
            Math.Abs(along.Y) == 1 && along.X == 0 && along.Z == 0 ? 1 :
            Math.Abs(along.Z) == 1 && along.X == 0 && along.Y == 0 ? 2 : -1;
        if (axis < 0)
            return false;
        var sign = axis == 0 ? along.X : axis == 1 ? along.Y : along.Z;
        var floor = stock.Faces[6];
        var opening = stock.Faces[5];
        if (!ReadHeldPlaneLevel(GetFace(floor), axis, out var bottom) ||
            !ReadHeldPlaneLevel(GetFace(opening), axis, out var top))
            return false;
        bottom *= sign;
        top *= sign;
        var height = ((RoundedInterval)top).TightSubtract(bottom);
        if (!(height.Low > clearance.High && radius > height.TightAdd(clearance).High))
            return false;

        var rail = ((RoundedInterval)bottom).TightAdd(radius);
        for (var i = 7; i <= 10; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var wall = stock.Faces[i];
            var form = GetFace(wall);
            if (!ReadHeldPlaneLevel(form, (axis + 1) % 3, out _) && !ReadHeldPlaneLevel(form, (axis + 2) % 3, out _))
                continue;

            // Height is affine on this planar face. Its maximum on the trimmed face occurs on a held side.
            var highest = double.NegativeInfinity;
            foreach (var id in GetFaceEdgeIds(wall))
            {
                var edge = GetEdge(id);
                if (!IsAffineBooleanEdge(edge.Curve))
                    return false;
                var start = edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right);
                var end = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
                highest = Math.Max(highest, Math.Max(sign * ReadCoordinate(start, axis), sign * ReadCoordinate(end, axis)));
            }
            if (!double.IsFinite(highest) || !(rail.Low > ((RoundedInterval)highest).TightAdd(clearance).High))
                continue;

            if (!CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            limit = (floor, wall, opening, top - bottom);
            return true;
        }
        return false;

        static bool ReadHeldPlaneLevel(BrepFace face, int axis, out double level)
        {
            var controls = face.NurbsForm.ControlPoints;
            level = ReadCoordinate(controls[0], axis);
            foreach (var point in controls)
                if (ReadCoordinate(point, axis) != level)
                    return false;
            return double.IsFinite(level);
        }

        static double ReadCoordinate(Point3d point, int axis) => axis == 0 ? point.X : axis == 1 ? point.Y : point.Z;
    }

    private HashSet<BrepEdgeId>? ReadClosedPocketSelection(ReadOnlySpan<BrepEdgeRound> rounds)
    {
        if (rounds.Length != 8 || (_faces.Length, _loops.Length, _edges.Length, _vertices.Length) != (15, 16, 36, 24) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            _faces.Any(face => face.Loops.Length is < 1 or > 2 || face.MassAttribute.HasValue || face.OffsetDefinition is not null ||
                face.ScrewSweepDefinition is not null || face.ProceduralSweep is not null || face.ProceduralBlend is not null ||
                face.DraftedSurface is not null) || _edges.Any(edge => edge.MassAttribute.HasValue) ||
            _vertices.Any(vertex => vertex.MassAttribute.HasValue))
            return null;

        var radius = rounds[0].Radius;
        var selection = new HashSet<BrepEdgeId>();
        foreach (var round in rounds)
            if (round.Radius != radius || !selection.Add(round.Edge))
                return null;
        return selection;
    }

    private TightClosedPocketStock? ReadTightClosedPocket(HashSet<BrepEdgeId> selected, double? constructionRadius, double tolerance,
        CancellationToken cancellationToken)
    {
        var origin = _vertices[0].Point;
        var scale = _vertices.Max(vertex => vertex.Point.OffsetFrom(origin).MaximumMagnitude);
        var extent = Math.Max(scale, _vertices.Max(vertex => vertex.Point.MaximumMagnitude));
        var resolution = CertifiedGeometry.Gamma(512) * extent;
        if (!(scale > 0 && resolution > 0 && resolution <= tolerance / 8))
            return null;
        var angular = resolution / scale;
        var roofIndex = Array.FindIndex(_faces, face => face.Loops.Length == 2);
        if (roofIndex < 0 || ReadRoundPlane(new(roofIndex), origin, 8 * resolution) is not { } roof)
            return null;

        BrepFaceId? floor = null;
        var xHint = default(Vector3d);
        var cylinders = new List<CylinderFaceLabel>(4);
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            if (_faces[i].SurfaceLabel is CylinderFaceLabel cylinder)
            {
                cylinders.Add(cylinder);
                continue;
            }
            if (_faces[i].SurfaceLabel is not null || ReadRoundPlane(id, origin, 8 * resolution) is not { } plane)
                return null;
            if (xHint == default && Math.Abs(plane.Normal.Dot(roof.Normal)) <= angular)
                xHint = plane.Normal.Scale(-1);
            if (!selected.SetEquals(GetFaceEdgeIds(id)))
                continue;
            if (floor.HasValue)
                return null;
            floor = id;
        }
        if (floor is not { } cap || cylinders.Count != 4 || xHint == default ||
            !Frame3d.TryCreateFromStep(origin, roof.Normal, xHint, out var axes))
            return null;

        var coordinates = Array.ConvertAll(_vertices, vertex => axes.ToLocal(vertex.Point));
        Point3d min = new(coordinates.Min(p => p.X), coordinates.Min(p => p.Y), coordinates.Min(p => p.Z));
        Point3d max = new(coordinates.Max(p => p.X), coordinates.Max(p => p.Y), coordinates.Max(p => p.Z));
        if (!Frame3d.TryCreateFromStep(axes.ToWorld(min), axes.ZAxis, axes.XAxis, out var frame))
            return null;
        var bounds = Bounds3d.Empty;
        foreach (var id in selected)
        {
            var edge = _edges[id.Index];
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                edge.Tolerance != 0 || edge.CurveLabel is not null || edge.RayTraversalIsReversed)
                return null;
            bounds = bounds.Include(frame.ToLocal(_vertices[start.Index].Point)).Include(frame.ToLocal(_vertices[end.Index].Point));
        }

        var size = max.OffsetFrom(min);
        var (length, width, height) = size;
        var (left, front, baseZ) = bounds.Min;
        var (right, back, maxZ) = bounds.Max;
        var small = cylinders[0].Radius;
        if (!(maxZ - baseZ <= resolution && left > resolution && front > resolution && baseZ > resolution &&
            length - right > resolution && width - back > resolution && small > resolution) ||
            (constructionRadius is { } radius && !(height - baseZ - radius > resolution && radius - small > resolution &&
                right - left - 2 * radius > resolution && back - front - 2 * radius > resolution)))
            return null;

        var dimensions = new TightClosedPocketDimensions(size, left, right, front, back, baseZ, small);
        Point3d[] sites =
        [default, new(length, 0, 0), new(length, width, 0), new(0, width, 0), new(0, 0, height),
         new(length, 0, height), new(length, width, height), new(0, width, height),
         new(left, front + small, height), new(left, back - small, height), new(left + small, back, height),
         new(right - small, back, height), new(right, back - small, height), new(right, front + small, height),
         new(right - small, front, height), new(left + small, front, height),
         new(left, front + small, baseZ), new(left, back - small, baseZ), new(left + small, back, baseZ),
         new(right - small, back, baseZ), new(right, back - small, baseZ), new(right, front + small, baseZ),
         new(right - small, front, baseZ), new(left + small, front, baseZ)];
        var stock = ReadTightClosedPocketIncidence(frame, dimensions, sites, origin, resolution, angular, cancellationToken,
            diagnosticRimLiftBudget: constructionRadius is null ? Math.Min(Tolerance, tolerance) : null);
        return stock is not null && stock.Faces[5].Index == roofIndex && stock.Faces[6] == cap ? stock : null;
    }

    private TightClosedPocketStock? ReadTightClosedPocketIncidence(Frame3d frame, TightClosedPocketDimensions dimensions,
        Point3d[] sites, Point3d origin, double resolution, double angular, CancellationToken cancellationToken,
        double? diagnosticRimLiftBudget)
    {
        var vertexSites = new int[_vertices.Length];
        var vertices = new BrepVertexId[_vertices.Length];
        var seen = new HashSet<int>();
        for (var i = 0; i < _vertices.Length; i++)
        {
            var site = FindTightPocketSite(sites, frame.ToLocal(_vertices[i].Point), resolution);
            if (site < 0 || !seen.Add(site))
                return null;
            vertexSites[i] = site;
            vertices[site] = new(i);
        }

        var edgeIds = new Dictionary<(int, int), BrepEdgeId>();
        var diagnosticRimLift = 0d;
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                !(edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right).OffsetFrom(_vertices[start.Index].Point).Length <= resolution) ||
                !(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left).OffsetFrom(_vertices[end.Index].Point).Length <= resolution))
                return null;
            var startSite = vertexSites[start.Index];
            var key = TightPocketEdgeKey(startSite, vertexSites[end.Index]);
            var id = new BrepEdgeId(i);
            var openingArc = key is ((9, 10) or (11, 12) or (13, 14) or (8, 15));
            if (!edgeIds.TryAdd(key, id) || openingArc && !HasCanonicalTightPocketArcClock(id, edge) ||
                !HasTightClosedPocketEdgeGeometry(edge, frame, dimensions, sites, key, startSite, resolution, angular, cancellationToken))
                return null;

            if (openingArc && diagnosticRimLiftBudget is { } budget)
            {
                // Diagnosis keeps the actual rim. Charge its certified held lift to the wall-height guard.
                if (!TryBoundEdgeTrimGap(id, Math.Max(budget, 8 * resolution), out var lift, cancellationToken))
                    return null;
                diagnosticRimLift = Math.Max(diagnosticRimLift, lift);
            }
            else if (!TryBoundEdgeTrimGap(id, 8 * resolution, out _, cancellationToken))
                return null;
        }

        Vector3d[] normals = [frame.ZAxis.Scale(-1), frame.XAxis.Scale(-1), frame.YAxis, frame.XAxis, frame.YAxis.Scale(-1),
            frame.ZAxis, frame.ZAxis, frame.XAxis, frame.YAxis.Scale(-1), frame.XAxis.Scale(-1), frame.YAxis];
        var faces = new BrepFaceId[_faces.Length];
        var cycles = new int[faces.Length][];
        TightClosedPocketExteriorCycles.CopyTo(cycles, 0);
        cycles[6] = [16, 17, 18, 19, 20, 21, 22, 23];
        for (var i = 0; i < 4; i++)
        {
            cycles[7 + i] = [16 + 2 * i, 17 + 2 * i, 9 + 2 * i, 8 + 2 * i];
            var next = (2 * i + 2) % 8;
            cycles[11 + i] = [17 + 2 * i, 16 + next, 8 + next, 9 + 2 * i];
        }
        if (!TryReadClosedPocketCycle([8, 9, 10, 11, 12, 13, 14, 15], edgeIds, out var innerRoof))
            return null;

        seen.Clear();
        for (var slot = 0; slot < cycles.Length; slot++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var cycle = cycles[slot];
            if (!TryReadClosedPocketCycle(cycle, edgeIds, out var outer))
                return null;
            var index = -1;
            for (var i = 0; i < _faces.Length; i++)
            {
                var loops = _faces[i].Loops;
                if (loops.Length != (slot == 5 ? 2 : 1) || !HasTightClosedPocketLoop(loops[0], outer) ||
                    slot == 5 && !HasTightClosedPocketLoop(loops[1], innerRoof))
                    continue;
                index = i;
                break;
            }
            if (index < 0 || !seen.Add(index))
                return null;
            var face = faces[slot] = new(index);
            if (slot < normals.Length)
            {
                var anchor = frame.ToWorld(sites[cycle[0]]);
                if (_faces[index].SurfaceLabel is not null || ReadRoundPlane(face, origin, 8 * resolution) is not { } plane ||
                    plane.Normal.Subtract(normals[slot]).Length > angular ||
                    Math.Abs(plane.Normal.Dot(anchor.OffsetFrom(origin)) - plane.Level) > resolution)
                    return null;
            }
            else if (!HasTightClosedPocketCylinder(_faces[index], frame, dimensions, slot - normals.Length, resolution, angular))
                return null;
        }
        return new(frame, dimensions, resolution, sites, faces, vertices, edgeIds, diagnosticRimLift);
    }

    private static bool TryReadClosedPocketCycle(ReadOnlySpan<int> cycle, Dictionary<(int, int), BrepEdgeId> edges,
        out HashSet<BrepEdgeId> expected)
    {
        expected = [];
        for (var i = 0; i < cycle.Length; i++)
        {
            if (!edges.TryGetValue(TightPocketEdgeKey(cycle[i], cycle[(i + 1) % cycle.Length]), out var edge))
                return false;
            expected.Add(edge);
        }
        return true;
    }

    private bool HasTightClosedPocketLoop(BrepLoopId id, HashSet<BrepEdgeId> expected)
    {
        var loop = _loops[id.Index];
        return loop.TrimCount == expected.Count && expected.SetEquals(loop.Edges.ToArray().Select(use => use.Edge));
    }

    private static bool HasTightClosedPocketCylinder(BrepFace face, Frame3d frame, TightClosedPocketDimensions dimensions,
        int corner, double resolution, double angular)
    {
        Vector3d[] localX = [new(1, 0, 0), new(0, -1, 0), new(-1, 0, 0), new(0, 1, 0)];
        var origin = frame.ToWorld(TightClosedPocketCorner(dimensions, corner, 0));
        if (!Frame3d.TryCreateFromStep(origin, frame.ZAxis, frame.ToWorld(localX[corner]), out var cornerFrame))
            return false;
        var localPocket = new TightPocketDimensions(dimensions.Size, 0, 0, 0, dimensions.Floor, dimensions.CornerRadius);
        return HasTightPocketCylinder(face, cornerFrame, localPocket, true, resolution, angular);
    }

    private static bool HasTightClosedPocketEdgeGeometry(BrepEdge edge, Frame3d frame, TightClosedPocketDimensions dimensions,
        Point3d[] sites, (int First, int Last) key, int sourceStart, double resolution, double angular,
        CancellationToken cancellationToken)
    {
        var layer = key.First / 8;
        var span = key.Last - key.First;
        var first = span == 7 ? key.Last : key.First;
        if (layer == 0 || key.Last / 8 != layer || span is not (1 or 7) || (first & 1) == 0)
            return edge.CurveLabel is null && IsAffineBooleanEdge(edge.Curve);

        var last = span == 7 ? key.First : key.Last;
        var corner = (first % 8) / 2;
        var sharp = TightClosedPocketCorner(dimensions, corner, sites[first].Z);
        if (edge.CurveLabel is { } label)
        {
            var a = sites[first];
            var b = sites[last];
            var center = new Point3d(a.X + b.X - sharp.X, a.Y + b.Y - sharp.Y, sharp.Z);
            if (label is not Circle3d circle || Math.Abs(circle.Radius - dimensions.CornerRadius) > resolution ||
                circle.Frame.ZAxis.Cross(frame.ZAxis).Length > angular || frame.ToLocal(circle.Center).OffsetFrom(center).Length > resolution)
                return false;
        }
        var canonical = new BSplineCurve(2, [frame.ToWorld(sites[first]), frame.ToWorld(sharp), frame.ToWorld(sites[last])],
            [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
        return edge.Curve.TryBoundCorrespondenceGap(edge.Interval, canonical, new(0, 1), out var gap,
            reverseSecond: sourceStart != first, cancellationToken: cancellationToken) && gap <= 8 * resolution;
    }

    private static Point3d TightClosedPocketCorner(TightClosedPocketDimensions dimensions, int corner, double level) => corner switch
    {
        0 => new(dimensions.Left, dimensions.Back, level),
        1 => new(dimensions.Right, dimensions.Back, level),
        2 => new(dimensions.Right, dimensions.Front, level),
        _ => new(dimensions.Left, dimensions.Front, level),
    };

    private bool TransferTightClosedPocketMetadata(TightClosedPocketStock stock, double radius, Brep result)
    {
        for (var i = 0; i < stock.Faces.Length; i++)
        {
            var old = _faces[stock.Faces[i].Index];
            var face = result._faces[i].WithTolerance(old.Tolerance);
            if (old.SurfaceLabel is CylinderFaceLabel cylinder)
            {
                if (face.SurfaceLabel is not CylinderFaceLabel ||
                    !face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
                    return false;
                face = face.WithSurfaceLabel(cylinder);
            }
            result._faces[i] = face;
        }

        var sites = stock.Sites.ToArray();
        for (var i = 16; i < sites.Length; i++)
            sites[i] = sites[i] with { Z = sites[i].Z + radius };
        var vertexSites = new int[result._vertices.Length];
        for (var i = 0; i < vertexSites.Length; i++)
        {
            var site = FindTightPocketSite(sites, stock.Frame.ToLocal(result._vertices[i].Point), stock.Resolution);
            vertexSites[i] = site;
            if (site >= 0)
                result._vertices[i] = result._vertices[i] with { Tolerance = _vertices[stock.Vertices[site].Index].Tolerance };
        }

        for (var i = 0; i < result._edges.Length; i++)
        {
            var edge = result._edges[i];
            var start = vertexSites[edge.StartVertex!.Value.Index];
            var end = vertexSites[edge.EndVertex!.Value.Index];
            if (start < 0 || end < 0 || start >= 16 && end >= 16 ||
                !stock.Edges.TryGetValue(TightPocketEdgeKey(start, end), out var source))
                continue;
            var old = _edges[source.Index];
            if (old.CurveLabel is Circle3d circle &&
                !HomogeneousBSplineCurve.MatchesConic(edge.Curve, circle.Frame, circle.Radius, circle.Radius))
                return false;
            result._edges[i] = edge with { Tolerance = old.Tolerance, CurveLabel = old.CurveLabel,
                RayTraversalIsReversed = old.RayTraversalIsReversed ^ (old.StartVertex != stock.Vertices[start]) };
        }
        return true;
    }
}
