// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/tspline.rs::patch_faces.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    // This route also handles a refused one-tensor completion. All incidence
    // keys are authored knot values. A geometric near miss at unrelated
    // parameters must never weld two vertices or merge two edges.
    internal static Brep CreateLocalTSplineSheet(TSplineSurface3d cage, double? tolerance, CancellationToken cancellationToken)
    {
        var patches = cage.ExtractLocalPatches(cancellationToken);
        if (patches.Count == 0)
            throw new NotSupportedException("The cage has no positive-area patches.");

        var columns = new Dictionary<double, SortedSet<double>>();
        var rows = new Dictionary<double, SortedSet<double>>();
        foreach (var patch in patches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var box = patch.Chart;
            Register(columns, box.Min.X, box.V);
            Register(columns, box.Max.X, box.V);
            Register(rows, box.Min.Y, box.U);
            Register(rows, box.Max.Y, box.U);
        }

        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new BrepLoop[patches.Count];
        var faces = new BrepFace[patches.Count];
        var uses = new BrepFaceUse[2 * patches.Count];
        var ids = new Dictionary<Point2d, BrepVertexId>();
        var pieces = new Dictionary<(Point2d Start, Point2d End), BrepEdgeId>();
        var sides = new List<(BrepEdgeId Edge, BrepTrim Trim, int Face)>();
        var bounds = Bounds3d.Empty;
        for (var index = 0; index < patches.Count; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (chart, surface) = patches[index];
            var trims = new List<BrepTrim>();
            for (var side = 0; side < 4; side++)
            {
                var alongU = side % 2 == 0;
                var extent = alongU ? chart.U : chart.V;
                var station = side switch { 0 => chart.Min.Y, 1 => chart.Max.X, 2 => chart.Max.Y, _ => chart.Min.X };
                var line = (alongU ? rows : columns)[station];
                var boundary = alongU ? surface.CreateIsoCurveAtV(side == 0 ? 0 : 1) :
                    surface.CreateIsoCurveAtU(side == 3 ? 0 : 1);
                var knots = line.GetViewBetween(extent.Min, extent.Max).ToArray();
                var reverse = side >= 2;
                for (var i = 1; i < knots.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var k = reverse ? knots.Length - i : i;
                    var first = knots[k - 1];
                    var last = knots[k];
                    var a = alongU ? new Point2d(first, station) : new Point2d(station, first);
                    var b = alongU ? new Point2d(last, station) : new Point2d(station, last);
                    var low = (first - extent.Min) / extent.Length;
                    var high = (last - extent.Min) / extent.Length;
                    if (!(0 <= low && low < high && high <= 1))
                        throw new NotSupportedException("A T-junction cannot be resolved in its patch chart.");
                    var uv0 = alongU ? new Point3d(low, side == 0 ? 0 : 1, 0) : new Point3d(side == 3 ? 0 : 1, low, 0);
                    var uv1 = alongU ? uv0 with { X = high } : uv0 with { Y = high };
                    if (!pieces.TryGetValue((a, b), out var id))
                    {
                        id = new(edges.Count);
                        var spline = boundary.Extract(new(low, high)).Reparameterize(new(0, 1));
                        var start = Vertex(a, spline.ControlPoints[0]);
                        var end = Vertex(b, spline.ControlPoints[^1]);
                        edges.Add(new(spline, new(0, 1), start, end));
                        pieces.Add((a, b), id);
                    }
                    var range = edges[id.Index].Interval;
                    var trim = new BSplineCurve(1, [uv0, uv1], [range.Min, range.Min, range.Max, range.Max]);
                    var use = new BrepTrim(id, null, reverse, trim);
                    trims.Add(use);
                    sides.Add((id, use, index));
                }
            }
            loops[index] = new(trims.ToArray());
            faces[index] = new(surface, [new(index)]);
            uses[index] = new(new(index), false);
            uses[index + faces.Length] = new(new(index), true);
        }

        var limit = tolerance ?? Math.Max(1e-5, bounds.Size.Length * 1e-6);
        if (!double.IsFinite(limit) || limit < 0)
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        for (var i = 0; i < vertices.Count; i++)
            vertices[i] = vertices[i] with { Tolerance = limit };
        for (var i = 0; i < edges.Count; i++)
        {
            var edge = edges[i];
            var curve = (BSplineCurve)edge.Curve;
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                !(curve.ControlPoints[0].OffsetFrom(vertices[start.Index].Point).Length <= limit) ||
                !(curve.ControlPoints[^1].OffsetFrom(vertices[end.Index].Point).Length <= limit))
                throw new NotSupportedException("A patch endpoint misses its shared corner.");
            edges[i] = edge with { Tolerance = limit };
        }

        // Prove the lift on the entire restricted side, including the long
        // neighbour of a T-junction. Equal chart keys alone do not establish
        // spatial continuity at a knot of full multiplicity.
        foreach (var (id, trim, face) in sides)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var curve = edges[id.Index];
            var surface = patches[face].Surface;
            if (!curve.Curve.TryBoundLiftGap(trim.ParameterCurve, surface, out var gap, curve.Interval,
                    resolution: limit, sufficientBound: limit, cancellationToken: cancellationToken) || !(gap <= limit))
                throw new NotSupportedException("A T-spline side does not have a certified common spatial edge.");
        }

        var sheet = new Brep(vertices.ToArray(), edges.ToArray(), loops, faces,
            [new(new(0), uses)], [new(true, [new(0)])], limit);
        if (sheet.CheckTopology(cancellationToken).Length != 0)
            throw new NotSupportedException("The patch boundaries do not form one valid T-spline sheet.");
        return sheet;

        BrepVertexId Vertex(Point2d key, Point3d point)
        {
            if (!ids.TryGetValue(key, out var vertex))
            {
                vertex = new(vertices.Count);
                ids.Add(key, vertex);
                vertices.Add(new(point));
                bounds = bounds.Include(point);
            }
            return vertex;
        }

        static void Register(Dictionary<double, SortedSet<double>> stations, double line, ParameterInterval extent)
        {
            if (!stations.TryGetValue(line, out var cuts))
                stations.Add(line, cuts = []);
            cuts.Add(extent.Min);
            cuts.Add(extent.Max);
        }
    }
}
