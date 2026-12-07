// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the chart contour and measured chord deviation in hlr/silhouette.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static List<BrepProjectedFaceSilhouette> ProjectFreeformSilhouettes(BrepFaceId face, BSplineSurface surface,
        FaceUvRegion region, Frame3d frame, CancellationToken cancellationToken, List<SpatialSilhouetteTrack>? spatialTracks)
    {
        const int grid = 128;
        const int stride = grid + 1;
        var domain = region.Domain;
        var support = surface.ActiveSurfaceBounds;
        var view = frame.ZAxis;
        var result = new List<BrepProjectedFaceSilhouette>();
        var retained = spatialTracks is null ? null : new List<SpatialSilhouetteTrack>();
        ImmutableArray<BrepFaceId> incident = retained is null ? default : [face];
        var values = new double[stride * stride];
        var hasRegularSite = false;
        for (var j = 0; j <= grid; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var i = 0; i <= grid; i++)
            {
                var value = Facing(Lattice(i, j));
                values[j * stride + i] = value;
                hasRegularSite |= double.IsFinite(value);
            }
        }
        if (!hasRegularSite)
            throw new ArithmeticException("The freeform silhouette chart has no regular samples.");

        var sites = new Dictionary<int, Point2d>();
        var links = new Dictionary<int, List<int>>();
        Span<int> crossingEdges = stackalloc int[4];
        for (var j = 0; j < grid; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var i = 0; i < grid; i++)
            {
                var bottom = j * stride + i;
                var top = bottom + stride;
                var count = 0;
                AddCrossing(2 * bottom, i, j, i + 1, j, crossingEdges, ref count);
                AddCrossing(2 * (bottom + 1) + 1, i + 1, j, i + 1, j + 1, crossingEdges, ref count);
                AddCrossing(2 * top, i, j + 1, i + 1, j + 1, crossingEdges, ref count);
                AddCrossing(2 * bottom + 1, i, j, i, j + 1, crossingEdges, ref count);
                if (count == 2)
                    Connect(crossingEdges[0], crossingEdges[1]);
                else if (count == 4)
                {
                    var center = Midpoint(Lattice(i, j), Lattice(i + 1, j + 1));
                    if ((Facing(center) > 0) == (values[bottom] > 0))
                    {
                        Connect(crossingEdges[0], crossingEdges[1]);
                        Connect(crossingEdges[2], crossingEdges[3]);
                    }
                    else
                    {
                        Connect(crossingEdges[0], crossingEdges[3]);
                        Connect(crossingEdges[1], crossingEdges[2]);
                    }
                }
            }
        }

        var ordered = links.Keys.Order().ToArray();
        var visited = new HashSet<int>();
        foreach (var start in ordered.Where(site => links[site].Count == 1).Concat(ordered))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!visited.Add(start))
                continue;
            var parameters = new List<Point2d> { sites[start] };
            var last = start;
            while (true)
            {
                var next = -1;
                foreach (var adjacent in links[last])
                    if (visited.Add(adjacent))
                    {
                        next = adjacent;
                        break;
                    }
                if (next < 0)
                    break;
                last = next;
                if (sites[last] != parameters[^1])
                    parameters.Add(sites[last]);
            }
            if (parameters.Count > 2 && links[last].Contains(start) && parameters[0] != parameters[^1])
                parameters.Add(parameters[0]);
            if (parameters.Count < 2)
                continue;

            var spatial = parameters.Select(Locate).ToArray();
            var chart = new Polyline3d([.. parameters.Select(p => new Point3d(p.X, p.Y, 0))]).ToBSplineCurve();
            var track = new Polyline3d(spatial);
            var deviation = ReadDeviation(parameters, spatial);
            foreach (var range in region.ClipParameterIntervals(chart, cancellationToken))
                if (ProjectSilhouetteChords(track, range.Min, range.Max, frame) is { } piece)
                {
                    result.Add(new(face, piece) { MaximumSampledDeviation = deviation });
                    retained?.Add(new(new(track, range), face, incident, deviation));
                }
        }
        if (retained is not null)
            spatialTracks!.AddRange(retained);
        return result;

        Point2d Lattice(int i, int j) => new(double.Lerp(domain.Min.X, domain.Max.X, i / (double)grid),
            double.Lerp(domain.Min.Y, domain.Max.Y, j / (double)grid));

        static Point2d Midpoint(Point2d a, Point2d b) => new(double.Lerp(a.X, b.X, .5), double.Lerp(a.Y, b.Y, .5));

        Point3d Locate(Point2d uv) => surface.Evaluate(uv.X, uv.Y);

        double Facing(Point2d uv)
        {
            var (_, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            return du.TryNormalizeDirection(out var u) && dv.TryNormalizeDirection(out var v) &&
                u.Cross(v).TryNormalizeDirection(out var normal) ? normal.Dot(view) : double.NaN;
        }

        static bool ChangesSign(double a, double b) => double.IsFinite(a) && double.IsFinite(b) && (a > 0) != (b > 0);

        Point2d FindZero(Point2d a, Point2d b, double first)
        {
            if (first == 0)
                return a;
            for (var i = 0; i < 50; i++)
            {
                var mid = Midpoint(a, b);
                var f = Facing(mid);
                if (!double.IsFinite(f) || mid == a || mid == b)
                    break;
                if (f == 0)
                    return mid;
                if ((f > 0) == (first > 0))
                    a = mid;
                else
                    b = mid;
            }
            return Midpoint(a, b);
        }

        void AddCrossing(int edge, int i, int j, int endI, int endJ, Span<int> crossings, ref int count)
        {
            var first = values[j * stride + i];
            var last = values[endJ * stride + endI];
            if (!ChangesSign(first, last))
                return;
            if (!sites.ContainsKey(edge))
                sites.Add(edge, last == 0 ? Lattice(endI, endJ) : FindZero(Lattice(i, j), Lattice(endI, endJ), first));
            crossings[count++] = edge;
        }

        void Connect(int a, int b)
        {
            if (!links.TryGetValue(a, out var from))
                links.Add(a, from = []);
            if (!links.TryGetValue(b, out var to))
                links.Add(b, to = []);
            from.Add(b);
            to.Add(a);
        }

        double ReadDeviation(List<Point2d> parameters, Point3d[] points)
        {
            var maximum = 0d;
            for (var i = 0; i + 1 < parameters.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = parameters[i];
                var b = parameters[i + 1];
                var mid = Midpoint(a, b);
                // The perpendicular is measured in grid units, including on charts with unequal scales.
                var across = new Vector2d(-(b.Y - a.Y) / domain.Height * domain.Width,
                    (b.X - a.X) / domain.Width * domain.Height);
                var left = Clamp(mid.Along(across, -1));
                var right = Clamp(mid.Along(across, 1));
                var first = Facing(left);
                if (!ChangesSign(first, Facing(right)))
                    continue;
                var exact = Locate(FindZero(left, right, first));
                maximum = Math.Max(maximum, new LineSegment3d(points[i], points[i + 1]).ClosestPointTo(exact).Distance);
            }
            return maximum;
        }

        Point2d Clamp(Point2d uv) => new(Math.Clamp(uv.X, support.Min.X, support.Max.X), Math.Clamp(uv.Y, support.Min.Y, support.Max.Y));
    }
}
