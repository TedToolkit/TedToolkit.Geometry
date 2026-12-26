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
        if (creases.IsEmpty)
            return AddSheetVertexLoops(loopPoints, cancellationToken);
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
        return BrepStitcher.Compose(sheets, preserveRadialOrder: true);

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
        var order = Enumerable.Range(0, _faces.Length)
            .OrderBy(i => alongU ? _faces[i].Surface.DomainU.Start : _faces[i].Surface.DomainV.Start).ToArray();
        foreach (var point in loopPoints)
        {
            var nearest = double.PositiveInfinity;
            var owner = -1;
            foreach (var index in order)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var support = _faces[index].Surface;
                if (!support.TryDropPoint(point, out var drop))
                    throw new ArithmeticException("The gap to a trimmed support piece could not be resolved.");
                if (drop.Distance <= tolerance)
                {
                    owner = index;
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

    // topology/brep/p7.rs::make_face_with_curves retains the supplied spatial position.
    private Brep AddSheetVertexLoops(ReadOnlySpan<Point3d> loopPoints, CancellationToken cancellationToken)
    {
        if (loopPoints.IsEmpty)
            return this;
        var sites = new List<(BrepFaceId Face, BrepVertex Vertex)>(loopPoints.Length);
        foreach (var point in loopPoints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            sites.Add((new(0), new(point) { Tolerance = Tolerance }));
        }
        return WithFaceVertexLoops(sites, cancellationToken);
    }
}
