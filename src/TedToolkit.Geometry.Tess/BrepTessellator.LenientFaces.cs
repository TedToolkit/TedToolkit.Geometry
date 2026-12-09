// Adapts solidcore-tess/src/mesher/{mod.rs,cdt.rs} lenient filling and region parity. See NOTICE.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private readonly record struct LenientBoundaryStation(Point2d Uv, int Edge, double Fraction, Coordinate3 Held);

    private sealed partial class Plan
    {
        // Constraint recovery can repeatedly scan the triangulation. Bound this optional retry
        // independently of the ordinary edge and interior budgets.
        private const int MaximumLenientChartSites = 512;

        private bool CanRecoverCrossingFace(BrepFaceId id)
        {
            var face = body.GetFace(id);
            if (face.Plane is not null || face.SurfaceLabel is not null || face.Loops.Length != 1 ||
                PeriodicFaceChart.FromSurface(face.Surface) != default || SurfaceMeshSizing.IsPlanar(face))
                return false;
            var loop = body.GetLoop(face.Loops[0]);
            if (loop.TrimCount < 3 || loop.TrimCount > MaximumLenientChartSites || loop.TrimCount != loop.Edges.Length)
                return false;
            foreach (var use in loop.Edges)
            {
                var radial = body.GetRadialEdgeUses(use.Edge);
                if (radial.Length != 1 || radial[0].Face != id)
                    return false;
            }
            return true;
        }

        private void CaptureLenientBoundary(BrepFaceId id, Node[][] boundary, ChartSpan?[][] spans, List<ChordUse> uses,
            BoundaryChordIntersections.Event[] crossings)
        {
            if (refusals is not { RecoverCrossingFaces: true } available ||
                !available.CrossingBoundaries.TryAdd(id.Index, null) || boundary is not [var row] ||
                row.Length < 3 || row.Length > MaximumLenientChartSites || !CanRecoverCrossingFace(id))
                return;

            // Strict crossing repairs can leave multiple distinct spatial samples at one rounded UV.
            // Keep only the chart and authoritative edge stations seen before any such repairs.
            var stations = new LenientBoundaryStation[row.Length];
            var slots = new HashSet<Point2d>();
            for (var i = 0; i < stations.Length; i++)
            {
                var node = row[i];
                if (node.IsSnapped || !node.Uv.IsFinite || !slots.Add(node.Uv) || spans[0][i] is not { } span)
                    return;
                var edge = span.Edge.Edge;
                if (_splitSamples.TryGetValue(edge, out var added) && added.Count > 0)
                    return;
                var sample = span.Edge.Start + (span.IsReversed ? 1 : 0);
                var sampled = _edges[edge];
                if (sampled.Fractions is not { } fractions || sampled.Vertices[sample] != node.Vertex)
                    return;
                stations[i] = new(node.Uv, edge, fractions[sample], _vertices[node.Vertex]);
            }
            var predicates = new PlanarPredicates(Array.ConvertAll(stations, station => station.Uv));
            foreach (var crossing in crossings)
                if (crossing.OtherEnd is null && ProperlyCrosses(uses[crossing.At].Start, uses[crossing.Other].Start))
                {
                    available.CrossingBoundaries[id.Index] = stations;
                    return;
                }

            bool ProperlyCrosses(int a, int c)
            {
                var b = (a + 1) % stations.Length;
                var d = (c + 1) % stations.Length;
                return predicates.Orientation(a, b, c) * predicates.Orientation(a, b, d) < 0 &&
                    predicates.Orientation(c, d, a) * predicates.Orientation(c, d, b) < 0;
            }
        }

        private bool TryFillLenientFace(BrepFaceId id, BrepFace face, bool reverse, LenientBoundaryStation[] boundary)
        {
            var chart = new List<Point2d>(boundary.Length);
            var fixedPositions = new HashSet<int>();
            var vertices = new List<int>(boundary.Length);
            foreach (var station in boundary)
            {
                var sampled = _edges[station.Edge];
                if (sampled.Fractions is not { } fractions)
                    return false;
                var at = Array.BinarySearch(fractions, station.Fraction);
                if (at < 0 || at > 0 && fractions[at - 1] == station.Fraction || at + 1 < fractions.Length && fractions[at + 1] == station.Fraction)
                    return false;
                var vertex = CoincidentRoot(sampled.Vertices[at]);
                if (_vertices[vertex] != station.Held)
                    return false;
                fixedPositions.Add(vertex);
                chart.Add(station.Uv);
                vertices.Add(vertex);
            }
            var pairedSliver = IsPairedSliver(boundary);
            if (fixedPositions.Count != boundary.Length && !pairedSliver)
                return false;

            if (options is { RefineSurfaceInterior: true })
            {
                var remaining = Math.Min(options.MaximumInteriorPointsPerFace, MaximumLenientChartSites - boundary.Length);
                if (remaining > 0)
                    AddLatticeSites(id, face, chart, chart.ToHashSet(), remaining);
            }
            var triangles = PlanarTriangulation.TriangulateOmittingCrossingSides(chart, boundary.Length) ?? [];
            if (triangles.Length == 0 && !pairedSliver)
                return false;

            var sites = new Point3d[chart.Count];
            var evaluated = new bool[chart.Count];
            for (var i = 0; i < boundary.Length; i++)
            {
                sites[i] = Position(vertices[i]);
                evaluated[i] = true;
            }
            var evaluator = TessellationSurfaceChart.AuthoredEvaluator(face);
            foreach (var triangle in triangles)
                for (var corner = 0; corner < 3; corner++)
                {
                    var vertex = triangle.GetVertex(corner);
                    if (evaluated[vertex])
                        continue;
                    var uv = chart[vertex];
                    var point = evaluator.Evaluate(uv.X, uv.Y);
                    if (!point.IsFinite)
                        return false;
                    sites[vertex] = point;
                    evaluated[vertex] = true;
                }

            // Finish all lifts and discard spatially degenerate facets before publishing any geometry.
            var retained = RetainLenientSpatialFacets(sites, triangles);
            if (pairedSliver)
            {
                if (retained.Length == 0)
                    retained = FanPairedSliver(chart, sites, boundary.Length);
                else if (chart.Count == boundary.Length)
                    retained = [retained[0]]; // All nondegenerate facets use the same three held positions.
            }
            if (retained.Length == 0)
                return false;
            var used = new bool[chart.Count];
            foreach (var (a, b, c) in retained)
                used[a] = used[b] = used[c] = true;
            for (var i = boundary.Length; i < chart.Count; i++)
                vertices.Add(used[i] ? Add(sites[i]) : -1);
            foreach (var triangle in retained)
            {
                var (a, b, c) = triangle;
                _triangles.Add(reverse ? new(vertices[a], vertices[c], vertices[b], id.Index) :
                    new(vertices[a], vertices[b], vertices[c], id.Index));
                _triangleParameters?.Add(TriangleParameters.Ordered(chart[a], chart[b], chart[c], reverse));
            }
            return true;
        }

        private static bool IsPairedSliver(LenientBoundaryStation[] boundary)
        {
            if (boundary.Length != 6)
                return false;
            var start = boundary[0].Held == boundary[1].Held ? 0 : 1;
            var a = boundary[start].Held;
            var b = boundary[start + 2].Held;
            var c = boundary[start + 4].Held;
            return a != b && b != c && c != a && a == boundary[start + 1].Held && b == boundary[start + 3].Held &&
                c == boundary[(start + 5) % boundary.Length].Held;
        }

        private static PlanarTriangulation.ChartTriangle[] FanPairedSliver(List<Point2d> chart, Point3d[] sites, int count)
        {
            // SolidCore fans a lenient loop from its first held node when every triangulated facet vanished.
            var predicates = new PlanarPredicates(chart);
            var fan = new List<PlanarTriangulation.ChartTriangle>();
            for (var i = 1; i + 1 < count; i++)
            {
                var orientation = predicates.Orientation(0, i, i + 1);
                if (orientation != 0)
                    fan.Add(orientation > 0 ? new(0, i, i + 1) : new(0, i + 1, i));
            }
            var retained = RetainLenientSpatialFacets(sites, [.. fan]);
            return retained.Length == 0 ? [] : [retained[0]];
        }

        private void AddLatticeSites(BrepFaceId id, BrepFace face, List<Point2d> chart, HashSet<Point2d> slots, int remaining)
        {
            var size = _sizes?.Faces[id.Index];
            var speed = size?.MeanSpeed ?? SurfaceMeshSizing.MeasureFace(face.Surface, measureCurvature: false).Speed;
            if (!(speed.X > 0 && speed.Y > 0 && double.IsFinite(speed.X) && double.IsFinite(speed.Y)))
                return;
            var origin = chart[0];
            var fixedMetric = chart.Select(uv => new Point2d((uv.X - origin.X) * speed.X, (uv.Y - origin.Y) * speed.Y)).ToList();
            if (fixedMetric.Any(point => !point.IsFinite))
                return;
            var width = fixedMetric.Max(point => point.X) - fixedMetric.Min(point => point.X);
            var height = fixedMetric.Max(point => point.Y) - fixedMetric.Min(point => point.Y);
            var step = size?.MaximumLength ?? options!.MaximumEdgeLength ?? Math.Max(width, height) / 5;
            int[][] rings = [[.. Enumerable.Range(0, chart.Count)]];
            foreach (var seed in InteriorLattice.Scan(fixedMetric, rings, step))
            {
                var uv = new Point2d(origin.X + seed.X / speed.X, origin.Y + seed.Y / speed.Y);
                if (!uv.IsFinite || !slots.Add(uv))
                    continue;
                chart.Add(uv);
                if (--remaining == 0)
                    break;
            }
        }
    }

    internal static PlanarTriangulation.ChartTriangle[] RetainLenientSpatialFacets(Point3d[] sites,
        PlanarTriangulation.ChartTriangle[] triangles)
    {
        var xy = new PlanarPredicates(Array.ConvertAll(sites, p => new Point2d(p.X, p.Y)));
        var yz = new PlanarPredicates(Array.ConvertAll(sites, p => new Point2d(p.Y, p.Z)));
        var zx = new PlanarPredicates(Array.ConvertAll(sites, p => new Point2d(p.Z, p.X)));
        // A folded spline can map distinct UV slots to equal spatial sites. The three robust
        // projected orientations also reject exactly collinear facets without a size threshold.
        return [.. triangles.Where(t => xy.Orientation(t.A, t.B, t.C) != 0 || yz.Orientation(t.A, t.B, t.C) != 0 ||
            zx.Orientation(t.A, t.B, t.C) != 0)];
    }
}
