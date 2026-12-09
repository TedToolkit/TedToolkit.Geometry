// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the concave pocket admission in solidcore/src/blend/blend_corner/tight_corner.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static readonly int[][] TightPocketFaceSites =
    [
        [0, 3, 2, 1], [0, 4, 7, 3], [3, 7, 6, 2], [1, 2, 6, 5],
        [4, 8, 9, 10, 11, 12, 13, 5, 6, 7], [0, 1, 5, 13, 19, 14, 8, 4],
        [14, 19, 18, 17, 16, 15], [14, 15, 9, 8], [16, 17, 11, 10], [18, 19, 13, 12],
        [15, 16, 10, 9], [17, 18, 12, 11],
    ];

    private sealed record TightPocketStock(Frame3d Frame, TightPocketDimensions Dimensions, double Resolution,
        Point3d[] Sites, BrepFaceId[] Faces, BrepVertexId[] Vertices, Dictionary<(int, int), BrepEdgeId> Edges);

    internal Brep? TryRoundTightConcavePocket(ReadOnlySpan<BrepEdgeRound> rounds, double tolerance,
        CancellationToken cancellationToken)
    {
        if (rounds.Length != 5 || (_faces.Length, _edges.Length, _vertices.Length) != (12, 30, 20) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) ||
            _faces.Any(face => face.Loops.Length != 1 || face.MassAttribute.HasValue || face.OffsetDefinition is not null ||
                face.ScrewSweepDefinition is not null || face.ProceduralSweep is not null || face.ProceduralBlend is not null ||
                face.DraftedSurface is not null) || _edges.Any(edge => edge.MassAttribute.HasValue) ||
            _vertices.Any(vertex => vertex.MassAttribute.HasValue))
            return null;

        var radius = rounds[0].Radius;
        var selection = new HashSet<BrepEdgeId>();
        foreach (var round in rounds)
            if (round.Radius != radius || !selection.Add(round.Edge))
                return null;

        var stock = ReadTightConcavePocket(selection, radius, tolerance, cancellationToken);
        if (stock is null || !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;

        var leftReversed = _edges[stock.Edges[(9, 10)].Index].StartVertex != stock.Vertices[9];
        var rightReversed = _edges[stock.Edges[(11, 12)].Index].StartVertex != stock.Vertices[11];
        var result = BrepPrimitives.CreateTightConcavePocket(stock.Dimensions, radius, Tolerance, leftReversed, rightReversed)
            .Transform(Transform3d.FromFrame(stock.Frame), preserveTolerances: true);
        if ((result.Faces.Length, result.Edges.Length, result.Vertices.Length) != (17, 39, 24) ||
            !TransferTightPocketMetadata(stock, radius, result))
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        return result.IsManifoldSolid && result.GetMaterialCensus() == (1, 0) &&
            result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ? result : null;
    }

    private TightPocketStock? ReadTightConcavePocket(HashSet<BrepEdgeId> selected, double radius, double tolerance,
        CancellationToken cancellationToken)
    {
        var origin = _vertices[0].Point;
        var scale = _vertices.Max(vertex => vertex.Point.OffsetFrom(origin).MaximumMagnitude);
        var extent = Math.Max(scale, _vertices.Max(vertex => vertex.Point.MaximumMagnitude));
        var resolution = CertifiedGeometry.Gamma(512) * extent;
        if (!(scale > 0 && resolution > 0 && resolution <= tolerance / 8))
            return null;

        var angular = resolution / scale;
        BrepFaceId? floorFace = null;
        BrepEdgeId opening = default;
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(i);
            var edges = GetFaceEdgeIds(id);
            if (edges.Length != 6 || !selected.IsSubsetOf(edges))
                continue;
            if (floorFace.HasValue)
                return null;
            floorFace = id;
            opening = edges.Single(edge => !selected.Contains(edge));
        }
        if (floorFace is not { } floor || ReadRoundPlane(floor, origin, 8 * resolution) is not { } floorPlane)
            return null;

        var uses = GetRadialEdgeUses(opening);
        if (uses.Length != 2 || uses[0].Face != floor && uses[1].Face != floor ||
            ReadRoundPlane(uses[0].Face == floor ? uses[1].Face : uses[0].Face, origin, 8 * resolution) is not { } frontPlane ||
            Math.Abs(floorPlane.Normal.Dot(frontPlane.Normal)) > angular)
            return null;
        var xHint = floorPlane.Normal.Cross(frontPlane.Normal);
        if (!Frame3d.TryCreateFromStep(origin, floorPlane.Normal, xHint, out var axes))
            return null;

        var localVertices = Array.ConvertAll(_vertices, vertex => axes.ToLocal(vertex.Point));
        Point3d minimum = new(localVertices.Min(point => point.X), localVertices.Min(point => point.Y), localVertices.Min(point => point.Z));
        Point3d maximum = new(localVertices.Max(point => point.X), localVertices.Max(point => point.Y), localVertices.Max(point => point.Z));
        if (!Frame3d.TryCreateFromStep(axes.ToWorld(minimum), axes.ZAxis, axes.XAxis, out var frame) ||
            _edges[opening.Index] is not { StartVertex: { } start, EndVertex: { } end })
            return null;

        var size = maximum.OffsetFrom(minimum);
        var first = frame.ToLocal(_vertices[start.Index].Point);
        var last = frame.ToLocal(_vertices[end.Index].Point);
        var left = Math.Min(first.X, last.X);
        var right = Math.Max(first.X, last.X);
        var back = 0d;
        foreach (var id in GetFaceEdgeIds(floor))
        {
            if (_edges[id.Index] is not { StartVertex: { } a, EndVertex: { } b })
                return null;
            back = Math.Max(back, Math.Max(frame.ToLocal(_vertices[a.Index].Point).Y, frame.ToLocal(_vertices[b.Index].Point).Y));
        }
        var cylinders = _faces.Select(face => face.SurfaceLabel).OfType<CylinderFaceLabel>().ToArray();
        if (cylinders.Length != 2)
            return null;
        var small = cylinders[0].Radius;
        var floorLevel = first.Z;
        var (length, width, height) = size;
        if (!(Math.Abs(first.Y) <= resolution && Math.Abs(last.Y) <= resolution && Math.Abs(first.Z - last.Z) <= resolution &&
            left > resolution && length - right > resolution && width - back > resolution && floorLevel > resolution &&
            small > resolution && radius - small > resolution && right - left - 2 * radius > resolution &&
            back - radius > resolution && height - floorLevel - radius > resolution))
            return null;

        var dimensions = new TightPocketDimensions(size, left, right, back, floorLevel, small);
        Point3d[] sites =
        [default, new(length, 0, 0), new(length, width, 0), new(0, width, 0), new(0, 0, height),
         new(length, 0, height), new(length, width, height), new(0, width, height),
         new(left, 0, height), new(left, back - small, height), new(left + small, back, height),
         new(right - small, back, height), new(right, back - small, height), new(right, 0, height),
         new(left, 0, floorLevel), new(left, back - small, floorLevel), new(left + small, back, floorLevel),
         new(right - small, back, floorLevel), new(right, back - small, floorLevel), new(right, 0, floorLevel)];

        var stock = ReadTightPocketIncidence(frame, dimensions, sites, origin, resolution, angular, cancellationToken);
        if (stock is null || stock.Faces[6] != floor || stock.Edges[(14, 19)] != opening)
            return null;
        for (var i = 14; i < 19; i++)
        {
            var id = stock.Edges[(i, i + 1)];
            var edge = _edges[id.Index];
            if (!selected.Contains(id) || edge.Tolerance != 0 || edge.CurveLabel is not null || edge.RayTraversalIsReversed)
                return null;
        }
        return stock;
    }

    private TightPocketStock? ReadTightPocketIncidence(Frame3d frame, TightPocketDimensions dimensions, Point3d[] sites,
        Point3d origin, double resolution, double angular, CancellationToken cancellationToken)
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
            if (!edgeIds.TryAdd(key, id) || key is ((9, 10) or (11, 12)) && !HasCanonicalTightPocketArcClock(id, edge) ||
                !HasTightPocketEdgeGeometry(edge, frame, dimensions, sites, key, startSite == key.Item2,
                    resolution, angular, cancellationToken) || !TryBoundEdgeTrimGap(id, 8 * resolution, out _, cancellationToken))
                return null;
        }

        Vector3d[] normals = [frame.ZAxis.Scale(-1), frame.XAxis.Scale(-1), frame.YAxis, frame.XAxis, frame.ZAxis,
            frame.YAxis.Scale(-1), frame.ZAxis, frame.XAxis, frame.YAxis.Scale(-1), frame.XAxis.Scale(-1)];
        var faces = new BrepFaceId[_faces.Length];
        seen.Clear();
        for (var slot = 0; slot < TightPocketFaceSites.Length; slot++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var cycle = TightPocketFaceSites[slot];
            var expected = new HashSet<BrepEdgeId>();
            for (var i = 0; i < cycle.Length; i++)
            {
                if (!edgeIds.TryGetValue(TightPocketEdgeKey(cycle[i], cycle[(i + 1) % cycle.Length]), out var edge))
                    return null;
                expected.Add(edge);
            }
            var index = -1;
            for (var i = 0; i < _faces.Length; i++)
                if (_loops[_faces[i].Loops[0].Index].TrimCount == cycle.Length && expected.SetEquals(GetFaceEdgeIds(new(i))))
                {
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
            else if (!HasTightPocketCylinder(_faces[index], frame, dimensions, slot == 10, resolution, angular))
                return null;
        }
        return new(frame, dimensions, resolution, sites, faces, vertices, edgeIds);
    }

    private bool HasCanonicalTightPocketArcClock(BrepEdgeId id, BrepEdge edge)
    {
        // The retained arc and both authored UV guides must already use the builder's unit interval.
        if (edge.Interval != new ParameterInterval(0, 1) || edge.Curve.DomainStart != 0 || edge.Curve.DomainEnd != 1)
            return false;
        foreach (var use in GetRadialEdgeUses(id))
        {
            var trim = GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            if (trim is BoundedUvCurve bounded && (bounded.Source.DomainStart != 0 || bounded.Source.DomainEnd != 1) ||
                trim.DomainStart != 0 || trim.DomainEnd != 1)
                return false;
        }
        return true;
    }

    private static bool HasTightPocketCylinder(BrepFace face, Frame3d frame, TightPocketDimensions dimensions, bool left,
        double resolution, double angular)
    {
        if (face.SurfaceLabel is not CylinderFaceLabel label)
            return false;
        var radius = dimensions.CornerRadius;
        var center = frame.ToLocal(label.Frame.Origin);
        var x = left ? dimensions.Left + radius : dimensions.Right - radius;
        return Math.Abs(label.Radius - radius) <= resolution && label.Frame.ZAxis.Cross(frame.ZAxis).Length <= angular &&
            double.Hypot(center.X - x, center.Y - (dimensions.Back - radius)) <= resolution &&
            face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)) &&
            (HasTightPocketRuledQuarter(face.Surface, frame, dimensions, left, resolution) ||
             HasTightPocketRuledQuarter(face.Surface.SwapUV(), frame, dimensions, left, resolution));
    }

    private static bool HasTightPocketRuledQuarter(BSplineSurface chart, Frame3d frame, TightPocketDimensions dimensions,
        bool left, double resolution)
    {
        var count = chart.ControlPointCountV;
        var radius = dimensions.CornerRadius;
        var separation = 64 * resolution;
        if (chart.DegreeU != 2 || chart.ControlPointCountU != 3 || chart.DegreeV is < 1 or > 3 ||
            count != chart.DegreeV + 1 || chart.Weights.IsEmpty || radius <= separation ||
            !IsClampedTightPocketBezier(chart.KnotsU, 3) || !IsClampedTightPocketBezier(chart.KnotsV, count))
            return false;

        var side = left ? dimensions.Left : dimensions.Right;
        var direction = left ? 1 : -1;
        var back = dimensions.Back;
        var first = new Point2d(side, back - radius);
        var last = new Point2d(side + direction * radius, back);
        var start = frame.ToLocal(chart.ControlPoints[0]);
        if (double.Hypot(start.X - last.X, start.Y - last.Y) <= resolution)
            (first, last) = (last, first);
        ReadOnlySpan<Point2d> expected = [first, new(side, back), last];
        var weight = chart.Weights[0];
        var weightRoundoff = CertifiedGeometry.Gamma(32);
        Span<double> levels = stackalloc double[4];
        for (var i = 0; i < count; i++)
            levels[i] = frame.ToLocal(chart.ControlPoints[i]).Z;

        var sense = levels[count - 1] > levels[0] ? 1 : -1;
        if (Math.Min(levels[0], levels[count - 1]) > dimensions.Floor + resolution ||
            Math.Max(levels[0], levels[count - 1]) < dimensions.Size.Z - resolution)
            return false;
        for (var i = 1; i < count; i++)
            if (!(sense * (levels[i] - levels[i - 1]) > separation))
                return false;

        // A sphere/cylinder locus and equal boundary lifts permit a folded interior. Positive product weights
        // and separated axial rows give a regular quarter-by-straight chart over the entire held rectangle.
        // Projecting XY along the quarter chord separates its angular controls by the radius. Errors of at most
        // resolution in the other coordinate bound the cross derivatives below the corresponding main derivatives.
        for (var u = 0; u < 3; u++)
        {
            var row = u * count;
            var rowWeight = chart.Weights[row];
            var expectedWeight = u == 1 ? Math.Sqrt(.5) : 1;
            if (!(Math.Abs(rowWeight / weight - expectedWeight) <= weightRoundoff))
                return false;
            for (var v = 0; v < count; v++)
            {
                var point = frame.ToLocal(chart.ControlPoints[row + v]);
                if (chart.Weights[row + v] != rowWeight ||
                    !(double.Hypot(point.X - expected[u].X, point.Y - expected[u].Y) <= resolution) ||
                    !(Math.Abs(point.Z - levels[v]) <= resolution))
                    return false;
            }
        }
        return true;
    }

    private static bool IsClampedTightPocketBezier(ReadOnlySpan<double> knots, int count) =>
        knots[count - 1] == knots[0] && knots[count] == knots[^1] && knots[0] < knots[^1];

    private static bool HasTightPocketEdgeGeometry(BrepEdge edge, Frame3d frame, TightPocketDimensions dimensions, Point3d[] sites,
        (int First, int Last) key, bool reversed, double resolution, double angular, CancellationToken cancellationToken)
    {
        if (key is not ((9, 10) or (11, 12) or (15, 16) or (17, 18)))
            return edge.CurveLabel is null && IsAffineBooleanEdge(edge.Curve);

        var first = sites[key.First];
        var last = sites[key.Last];
        var left = key.First is 9 or 15;
        var cornerX = left ? dimensions.Left : dimensions.Right;
        var radius = dimensions.CornerRadius;
        if (edge.CurveLabel is { } label)
        {
            if (label is not Circle3d circle || Math.Abs(circle.Radius - radius) > resolution ||
                circle.Frame.ZAxis.Cross(frame.ZAxis).Length > angular)
                return false;
            var expectedCenter = new Point3d(cornerX + (left ? radius : -radius), dimensions.Back - radius, first.Z);
            if (frame.ToLocal(circle.Center).OffsetFrom(expectedCenter).Length > resolution)
                return false;
        }
        var sharp = new Point3d(cornerX, dimensions.Back, first.Z);
        var canonical = new BSplineCurve(2, [frame.ToWorld(first), frame.ToWorld(sharp), frame.ToWorld(last)],
            [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
        return edge.Curve.TryBoundCorrespondenceGap(edge.Interval, canonical, new(0, 1), out var gap,
            reverseSecond: reversed, cancellationToken: cancellationToken) && gap <= 8 * resolution;
    }

    private bool TransferTightPocketMetadata(TightPocketStock stock, double radius, Brep result)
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

        // Outer and top positions are unchanged. The lower positions identify the six shortened uprights.
        var sites = stock.Sites.ToArray();
        for (var i = 14; i < sites.Length; i++)
            sites[i] = sites[i] with { Z = sites[i].Z + radius };
        var dimensions = stock.Dimensions;
        var left = new Point3d(dimensions.Left + radius, 0, dimensions.Floor);
        var right = new Point3d(dimensions.Right - radius, 0, dimensions.Floor);
        var vertexSites = new int[result._vertices.Length];
        for (var i = 0; i < vertexSites.Length; i++)
        {
            var local = stock.Frame.ToLocal(result._vertices[i].Point);
            var site = FindTightPocketSite(sites, local, stock.Resolution);
            if (site >= 0)
                result._vertices[i] = result._vertices[i] with { Tolerance = _vertices[stock.Vertices[site].Index].Tolerance };
            else if (local.OffsetFrom(left).Length <= stock.Resolution)
                site = 20;
            else if (local.OffsetFrom(right).Length <= stock.Resolution)
                site = 21;
            vertexSites[i] = site;
        }

        for (var i = 0; i < result._edges.Length; i++)
        {
            var edge = result._edges[i];
            var start = vertexSites[edge.StartVertex!.Value.Index];
            var end = vertexSites[edge.EndVertex!.Value.Index];
            var key = TightPocketEdgeKey(start, end);
            if (key == (20, 21))
            {
                start = start == 20 ? 14 : 19;
                key = (14, 19);
            }
            else if (start is < 0 or >= 20 || end is < 0 or >= 20 || start >= 14 && end >= 14)
                continue;
            if (!stock.Edges.TryGetValue(key, out var source))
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

    private static (int, int) TightPocketEdgeKey(int a, int b) => a < b ? (a, b) : (b, a);

    private static int FindTightPocketSite(ReadOnlySpan<Point3d> sites, Point3d point, double resolution)
    {
        for (var i = 0; i < sites.Length; i++)
            if (point.OffsetFrom(sites[i]).Length <= resolution)
                return i;
        return -1;
    }
}
