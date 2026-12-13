// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Recognizes the through-corner notch used by blend/fillet_executive/session/overflow_first.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record NotchedOutlineStock(Frame3d Frame, Vector3d Size, double NotchX, double NotchY, double NotchHeight,
        double GeometryBound);

    private NotchedOutlineStock? ReadNotchedOutlineStock(ReadOnlySpan<BrepEdgeRound> selection, double tolerance, CancellationToken token)
    {
        if (selection.Length != 4 || this is not { Faces.Length: 9, Loops.Length: 9, Edges.Length: 21, Vertices.Length: 14 } ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) || _vertices.Any(vertex => vertex.MassAttribute is not null) ||
            _edges.Any(edge => edge is not { MassAttribute: null, CurveLabel: null, StartVertex: not null, EndVertex: not null }) ||
            _faces.Any(face => face is not { Loops.Length: 1, SurfaceLabel: null, MassAttribute: null, Tolerance: 0,
                ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null,
                ScrewSweepDefinition: null, NativeScrewProvenance: null }))
            return null;

        var edges = selection.ToArray().Select(round => round.Edge).ToHashSet();
        if (edges.Count != 4 || edges.Any(id => (uint)id.Index >= (uint)_edges.Length))
            return null;
        var caps = Enumerable.Range(0, _faces.Length).Select(index => new BrepFaceId(index)).Where(id =>
        {
            var loop = GetLoop(GetFace(id).Loops[0]);
            return loop.Edges.Length == 4 && loop.TrimCount == 4 && loop.Edges.ToArray().All(use => edges.Contains(use.Edge));
        }).ToArray();
        if (caps is not [var cap] || !AffineSurfaceChart.TryCreate(GetFace(cap).Surface, out var capChart))
            return null;

        var start = GetLoop(GetFace(cap).Loops[0]).Edges[0].Edge;
        var guide = GetEdge(start);
        var from = GetVertex(guide.StartVertex!.Value).Point;
        var axis = GetVertex(guide.EndVertex!.Value).Point.OffsetFrom(from);
        var up = capChart.Frame.ZAxis.Scale(ReadOutwardFaceUse(cap).IsReversed ? -1 : 1);
        if (!Frame3d.TryCreate(from, axis, up.Cross(axis), out var reference))
            return null;
        var local = _vertices.Select(vertex => reference.ToLocal(vertex.Point)).ToArray();
        var x = new ParameterInterval(local.Min(point => point.X), local.Max(point => point.X));
        var y = new ParameterInterval(local.Min(point => point.Y), local.Max(point => point.Y));
        var z = new ParameterInterval(local.Min(point => point.Z), local.Max(point => point.Z));
        var scale = Math.Max(x.Length, Math.Max(y.Length, z.Length));
        var bound = scale * CertifiedGeometry.Gamma(1024);
        if (!(bound > 0 && bound < tolerance / 8 && Math.Abs(z.Max) <= bound))
            return null;

        Point3d[] bottomCorners = [new(x.Min, y.Min, z.Min), new(x.Max, y.Min, z.Min), new(x.Min, y.Max, z.Min), new(x.Max, y.Max, z.Min)];
        var missing = bottomCorners.Where(point => !local.Any(vertex => Near(vertex, point, bound))).ToArray();
        if (missing is not [var notchCorner])
            return null;
        var insetX = reference.XAxis.Scale(notchCorner.X == x.Min ? 1 : -1);
        var insetY = reference.YAxis.Scale(notchCorner.Y == y.Min ? 1 : -1);
        var (width, depth) = (x.Length, y.Length);
        // Express the missing corner at (width, 0, 0), independent of cap loop and request order.
        if (insetX.Scale(-1).Cross(insetY).Dot(up) < 0)
        {
            (insetX, insetY) = (insetY, insetX);
            (width, depth) = (depth, width);
        }
        var origin = reference.ToWorld(notchCorner).Along(insetX, width);
        if (!Frame3d.TryCreate(origin, insetX.Scale(-1), insetY, out var box))
            return null;
        var size = new Vector3d(width, depth, z.Length);
        local = _vertices.Select(vertex => box.ToLocal(vertex.Point)).ToArray();
        var xCut = local.Where(point => Interior(point.X, width, bound)).Select(point => point.X).DefaultIfEmpty(double.NaN).First();
        var yCut = local.Where(point => Interior(point.Y, depth, bound)).Select(point => point.Y).DefaultIfEmpty(double.NaN).First();
        var roof = local.Where(point => Interior(point.Z, size.Z, bound)).Select(point => point.Z).DefaultIfEmpty(double.NaN).First();
        if (!(double.IsFinite(xCut) && double.IsFinite(yCut) && double.IsFinite(roof)) ||
            !MatchesNotchedOutlineBox(local, size, xCut, yCut, roof, bound, token) ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid || !CheckOutwardSolid(cancellationToken: token).IsOutward)
            return null;
        return new(box, size, width - xCut, yCut, roof, bound);

        static bool Interior(double value, double maximum, double reach) => value > reach && value < maximum - reach;
    }

    private bool MatchesNotchedOutlineBox(Point3d[] local, Vector3d size, double x, double y, double height,
        double reach, CancellationToken token)
    {
        // Top corners, retained bottom corners, and the seven vertices of the rectangular cut.
        Point3d[] points =
        [
            new(0, 0, size.Z), new(size.X, 0, size.Z), new(size.X, size.Y, size.Z), new(0, size.Y, size.Z),
            new(0, 0, 0), new(size.X, size.Y, 0), new(0, size.Y, 0),
            new(x, 0, 0), new(size.X, y, 0), new(x, y, 0),
            new(x, 0, height), new(size.X, 0, height), new(size.X, y, height), new(x, y, height),
        ];
        var labels = new int[local.Length];
        var occupied = new HashSet<int>();
        for (var i = 0; i < local.Length; i++)
        {
            var label = Array.FindIndex(points, target => Near(local[i], target, reach));
            if (label < 0 || !occupied.Add(label))
                return false;
            labels[i] = label;
        }

        // The six outer faces, two cut walls, and the cut roof. Match boundary incidence as well as vertex positions.
        int[][] cycles =
        [
            [0, 1, 2, 3], [2, 5, 6, 3], [3, 6, 4, 0], [0, 4, 7, 10, 11, 1], [1, 11, 12, 8, 5, 2],
            [7, 9, 8, 5, 6, 4], [8, 9, 13, 12], [9, 7, 10, 13], [11, 12, 13, 10],
        ];
        var expected = cycles.Select(cycle => cycle.Select((vertex, i) => Key(vertex, cycle[(i + 1) % cycle.Length])).ToHashSet()).ToArray();
        occupied.Clear();
        foreach (var face in _faces)
        {
            token.ThrowIfCancellationRequested();
            if (!AffineSurfaceChart.TryCreate(face.Surface, out var chart))
                return false;
            var loop = GetLoop(face.Loops[0]);
            if (loop.TrimCount != loop.Edges.Length)
                return false;
            var keys = new HashSet<int>();
            foreach (var use in loop.Edges)
            {
                var edge = GetEdge(use.Edge);
                var start = edge.StartVertex!.Value.Index;
                var end = edge.EndVertex!.Value.Index;
                var a = _vertices[start].Point;
                var b = _vertices[end].Point;
                if (!keys.Add(Key(labels[start], labels[end])) ||
                    Math.Abs(chart.Frame.ToLocal(a).Z) > reach || Math.Abs(chart.Frame.ToLocal(b).Z) > reach ||
                    BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                        { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true } ||
                    !Near(edge.Curve.Evaluate(edge.Interval.Min), a, reach) || !Near(edge.Curve.Evaluate(edge.Interval.Max), b, reach))
                    return false;
            }
            var index = Array.FindIndex(expected, cycle => cycle.SetEquals(keys));
            if (index < 0 || !occupied.Add(index))
                return false;
        }
        return true;

        static int Key(int a, int b) => 14 * Math.Min(a, b) + Math.Max(a, b);
    }

    private static bool Near(Point3d a, Point3d b, double reach) => a.OffsetFrom(b).Length <= reach;
}
