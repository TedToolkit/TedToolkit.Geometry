// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p8.rs::make_faces_with_curves and its crease isocurve cuts.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep SplitTrimmedSurfaceAtCreases(BSplineSurface support, ReadOnlySpan<double> creasesU,
        ReadOnlySpan<double> creasesV, ReadOnlySpan<Point3d> loopPoints, double tolerance, CancellationToken cancellationToken)
    {
        var alongU = !creasesU.IsEmpty;
        var creases = alongU ? creasesU : creasesV;
        // Periodic seam partitioning can already have produced adjacent faces
        // that share edges and endpoint IDs. Only a real crease separates sheets.
        if (creases.IsEmpty)
        {
            var trimmed = AddSheetVertexLoops(loopPoints, cancellationToken);
            return _faces.Length == 1 ? trimmed : trimmed.WithCoveredSewingVertexRoundoff(tolerance);
        }
        var box = support.ActiveSurfaceBounds;
        var transverse = alongU ? box.V : box.U;
        var zone = Math.Max(Tolerance, Math.Max(1e-9, tolerance));
        var body = this;
        foreach (var knot in creases)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var min = alongU ? new Point3d(knot, transverse.Min, 0) : new(transverse.Min, knot, 0);
            var max = alongU ? new Point3d(knot, transverse.Max, 0) : new(transverse.Max, knot, 0);
            var uv = new BSplineCurve(1, [min, max], [transverse.Min, transverse.Min, transverse.Max, transverse.Max]);
            var guide = new CurveOnSurface(support, uv);
            var spatial = BrepCurveGeometry.ToBoundedSpline(guide, transverse, zone);
            var faceCount = body._faces.Length;
            for (var i = 0; i < faceCount; i++)
            {
                var id = new BrepFaceId(i);
                var region = new FaceUvRegion(body, body.GetFace(id));
                var interval = alongU ? region.Domain.U : region.Domain.V;
                if (!(knot - interval.Min > 4 * region.Resolution && interval.Max - knot > 4 * region.Resolution))
                    continue;
                var crossings = region.FindCurveCuts(uv, out _, cancellationToken);
                var hasInterior = false;
                for (var j = 1; j < crossings.Length; j++)
                {
                    var middle = double.Lerp(crossings[j - 1], crossings[j], .5);
                    if (!region.IsInterior(guide.EvaluateUv(middle)))
                        continue;
                    hasInterior = true;
                    break;
                }
                if (!hasInterior)
                    continue;
                // The full guide keeps both sides of a bridged hole on the same trace and parameterization.
                if (body.SplitFaceByTraces(id, [new FaceCutGuide(spatial, guide)], zone, cancellationToken) is not { } split)
                    throw new ArithmeticException("A crease crossing the trim could not be installed.");
                body = split.Body;
            }
        }

        // The constructor publishes each occupied patch as its own sheet. The
        // crease geometry is coincident on adjacent sheets and can be sewn later.
        var cuts = alongU ? box.U : box.V;
        double[] stations = [cuts.Min, .. creases, cuts.Max];
        var faces = new BrepFace[body._faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = body._faces[i];
            var region = new FaceUvRegion(body, face);
            var interval = alongU ? region.Domain.U : region.Domain.V;
            var band = FindBand(interval, stations);
            if (!FitsBand(interval, band, region.Resolution))
            {
                // An unclipped control polygon can cross the crease while its trim stays in one band.
                var extent = Bounds3d.Empty;
                foreach (var curve in region.ReadTrimCurves())
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    extent = extent.Union(curve.GetEdgeExtremumBounds(new(curve.DomainStart, curve.DomainEnd), includeNativeKnots: true));
                }
                interval = alongU ? extent.X : extent.Y;
                band = FindBand(interval, stations);
                if (!FitsBand(interval, band, region.Resolution))
                    throw new ArithmeticException("A trimmed fragment spans more than one crease band.");
            }
            var patch = support.Extract(alongU ? new(band, box.V) : new(box.U, band));
            faces[i] = new(patch, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute);
        }
        var edges = (BrepEdge[])body._edges.Clone();
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = edges[i];
            if (edge.Curve is BSplineCurve spline && !edge.Interval.HasSameBounds(spline.DomainStart, spline.DomainEnd))
                edges[i] = edge with { Curve = spline.Extract(edge.Interval) };
        }
        var sliced = new Brep(body._vertices, edges, body._loops, faces, body._shells, body._regions, body._authoredRadialUses,
            tolerance: Tolerance);
        // As in topology/brep/p8.rs::make_faces_with_curves, distribute points before
        // splitting each occupied U patch again in V. An empty patch cannot own a point.
        var byFace = loopPoints.IsEmpty ? null : sliced.LoopPointsByPiece(loopPoints, alongU, tolerance, cancellationToken);
        var splitV = alongU && !creasesV.IsEmpty;
        if (faces.Length == 1 && !splitV)
            return sliced.AddSheetVertexLoops(loopPoints, cancellationToken);

        var sheets = new Brep[faces.Length];
        var keep = new bool[faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            keep[i] = true;
            var piece = faces.Length == 1 ? sliced : BrepStitcher.KeepFaces(sliced, keep, keepRadialOrder: true);
            keep[i] = false;
            var points = CollectionsMarshal.AsSpan(byFace?[i]);
            sheets[i] = splitV
                ? piece.SplitTrimmedSurfaceAtCreases(faces[i].Surface, [], creasesV, points, tolerance, cancellationToken)
                : piece.AddSheetVertexLoops(points, cancellationToken);
        }
        var assembled = BrepStitcher.Compose(sheets, preserveRadialOrder: true);
        // topology/brep/p9.rs covers twice the farthest incident endpoint gap.
        // Recover only measured roundoff at joins and newly extracted patch corners.
        return assembled.WithCoveredSewingVertexRoundoff(tolerance);

        static ParameterInterval FindBand(ParameterInterval interval, double[] stations)
        {
            var index = Array.BinarySearch(stations, interval.Midpoint);
            if (index < 0)
                index = ~index - 1;
            index = Math.Clamp(index, 0, stations.Length - 2);
            return new(stations[index], stations[index + 1]);
        }

        static bool FitsBand(ParameterInterval interval, ParameterInterval band, double resolution) =>
            interval.Min >= band.Min - 4 * resolution && interval.Max <= band.Max + 4 * resolution;
    }

    // topology/brep/p8.rs::loop_points_by_piece visits supports in ascending knot order.
    // A point shared by two patches belongs to the first one reached within the zone.
    private List<Point3d>?[] LoopPointsByPiece(ReadOnlySpan<Point3d> loopPoints, bool alongU, double tolerance,
        CancellationToken cancellationToken)
    {
        var byFace = new List<Point3d>?[_faces.Length];
        var pieces = Enumerable.Range(0, _faces.Length)
            .GroupBy(i => alongU ? _faces[i].Surface.DomainU.Start : _faces[i].Surface.DomainV.Start)
            .OrderBy(group => group.Key).Select(group => group.ToArray()).ToArray();
        foreach (var point in loopPoints)
        {
            var nearest = double.PositiveInfinity;
            var owner = -1;
            foreach (var group in pieces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var support = _faces[group[0]].Surface;
                if (!support.TryDropPoint(point, out var drop))
                    throw new ArithmeticException("The gap to a trimmed support piece could not be resolved.");
                if (drop.Distance <= tolerance)
                {
                    owner = ReadVertexLoopGroup(group, drop.Parameters, tolerance, cancellationToken);
                    break;
                }
                nearest = Math.Min(nearest, drop.Distance);
            }
            if (owner < 0)
                throw new ArgumentException(
                    $"The vertex loop point ({point.X:R}, {point.Y:R}, {point.Z:R}) lies on no piece of the creased surface that bounds a face. Nearest gap {nearest:R}.",
                    nameof(loopPoints));
            (byFace[owner] ??= []).Add(point);
        }
        return byFace;
    }

    // topology/brep/p8.rs::loop_points_by_group tests only the outer loop.
    // Use the spline winding about the dropped parameters so narrow arcs are
    // classified on their authored side even between successive display chords.
    private int ReadVertexLoopGroup(int[] group, Point2d uv, double tolerance, CancellationToken cancellationToken)
    {
        if (group.Length == 1)
            return group[0];
        foreach (var index in group)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var outer = _faces[index].Loops[0];
            var location = ClassifyLoopUv(new(index), outer, uv, tolerance).Location;
            if (location is BrepLoopUvLocation.Inside or BrepLoopUvLocation.Boundary)
                return index;
            if (location == BrepLoopUvLocation.Undetermined)
                throw new ArithmeticException("The outer loop containing the dropped point could not be resolved.");
        }
        return group[0];
    }

    // topology/brep/p7.rs::make_face_with_curves retains the supplied spatial position.
    private Brep AddSheetVertexLoops(ReadOnlySpan<Point3d> loopPoints, CancellationToken cancellationToken)
    {
        if (loopPoints.IsEmpty)
            return this;
        var sites = new List<(BrepFaceId Face, BrepVertex Vertex)>(loopPoints.Length);
        if (_faces.Length == 1)
            AddSites(new(0), loopPoints);
        else
        {
            var owners = LoopPointsByPiece(loopPoints, alongU: true, Tolerance, cancellationToken);
            for (var i = 0; i < owners.Length; i++)
                AddSites(new(i), CollectionsMarshal.AsSpan(owners[i]));
        }
        return WithFaceVertexLoops(sites, cancellationToken);

        void AddSites(BrepFaceId id, ReadOnlySpan<Point3d> points)
        {
            foreach (var point in points)
            {
                cancellationToken.ThrowIfCancellationRequested();
                sites.Add((id, new(point) { Tolerance = Tolerance }));
            }
        }
    }
}
