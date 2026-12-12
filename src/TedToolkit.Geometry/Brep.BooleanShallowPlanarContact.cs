// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the toleranced planar wedge in solidcore/tests/wr_614_coincident_strip_crossing.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static bool IsShallowPlanarStripContact(Brep first, Brep second, double band, CancellationToken cancellationToken,
        bool requireConvexOperands = false, double? maximumDepth = null, LineSegment3d? collapsedEdge = null)
    {
        if (!(band > 0 && double.IsFinite(band)) ||
            ReadPlanarStripBoundary(first, band, cancellationToken) is not { } a ||
            ReadPlanarStripBoundary(second, band, cancellationToken) is not { } b)
            return false;

        return (HasShallowOverlap(a, b) || HasShallowOverlap(b, a)) &&
            (!requireConvexOperands || IsConvex(a) && IsConvex(b));

        bool IsConvex(PlanarStripBoundary boundary)
        {
            foreach (var face in boundary.Faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (ProjectExtrema(boundary.Points, face).Maximum.High > boundary.Roundoff)
                    return false;
            }
            return true;
        }

        bool HasShallowOverlap(PlanarStripBoundary support, PlanarStripBoundary crossing)
        {
            foreach (var plane in support.Faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var supportBounds = ProjectExtrema(support.Points, plane);
                if (!(supportBounds.Maximum.High <= support.Roundoff && supportBounds.Minimum.High < -band))
                    continue;
                var cut = supportBounds.Maximum.High;
                var distances = Array.ConvertAll(crossing.Points, point => plane.Distance(point).TightSubtract(cut));
                var depth = -distances.Min(d => d.Low);
                if (!(depth <= band && distances.Any(d => d.High < 0) &&
                      distances.Any(d => d.Low > band)))
                    continue;
                if (maximumDepth is { } limit && !(depth <= limit + support.Roundoff + crossing.Roundoff))
                    continue;

                foreach (var wall in crossing.Faces)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!(plane.Normal.Dot(wall.Normal).High < -.5 &&
                          plane.Normal.Cross(wall.Normal).ScaledLength().Low > 1e-6))
                        continue;
                    var span = ProjectExtrema(wall.Points, plane);
                    if (!(span.Minimum.High < cut && span.Maximum.Low > cut + band))
                        continue;
                    var crossingBounds = ProjectExtrema(crossing.Points, wall);
                    if (!(crossingBounds.Maximum.High <= crossing.Roundoff && crossingBounds.Minimum.High < -band))
                        continue;
                    if (ClippedHullFitsBand(crossing.Points, distances, wall))
                        return true;
                }
            }
            return false;
        }

        bool ClippedHullFitsBand(RoundedVector3d[] points, RoundedInterval[] distances, PlanarStripFace wall)
        {
            // The result is in the hull of the crossing body clipped against the first support.
            // All vertices of the clipped hull are original vertices or crossings on hull edges.
            // Testing all opposite-side point pairs also covers hull edges not in the input topology.
            var heights = Array.ConvertAll(points, wall.Distance);
            for (var i = 0; i < points.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (distances[i].Low > 0)
                    continue;
                if (!(heights[i].Magnitude <= band) || !NearCollapsedEdge(points[i]))
                    return false;
                for (var j = 0; j < points.Length; j++)
                {
                    if (distances[j].High < 0 || collapsedEdge is null && heights[j].Magnitude <= band)
                        continue;
                    var step = distances[j] - distances[i];
                    if (!(step.Low > 0))
                        return false;
                    var parameter = new RoundedInterval(-distances[i].High, -distances[i].Low) / step;
                    if (!((heights[i] + parameter * (heights[j] - heights[i])).Magnitude <= band) ||
                        !NearCollapsedEdge(points[i] + (points[j] - points[i]) * parameter))
                        return false;
                }
            }
            return true;
        }

        bool NearCollapsedEdge(RoundedVector3d point)
        {
            if (collapsedEdge is not { } edge)
                return true;
            var start = new RoundedVector3d(edge.Start);
            var direction = new RoundedVector3d(edge.End) - start;
            var offset = point - start;
            var fraction = offset.Dot(direction) / direction.Dot(direction);
            return fraction.IsFinite &&
                (offset - direction * Math.Clamp((fraction.Low + fraction.High) / 2, 0, 1)).ScaledLength().High <= band;
        }

        static (RoundedInterval Minimum, RoundedInterval Maximum) ProjectExtrema(RoundedVector3d[] points, PlanarStripFace face)
        {
            var minimum = new RoundedInterval(double.PositiveInfinity, double.PositiveInfinity);
            var maximum = new RoundedInterval(double.NegativeInfinity, double.NegativeInfinity);
            foreach (var point in points)
            {
                var distance = face.Distance(point);
                minimum = new(Math.Min(minimum.Low, distance.Low), Math.Min(minimum.High, distance.High));
                maximum = new(Math.Max(maximum.Low, distance.Low), Math.Max(maximum.High, distance.High));
            }
            return (minimum, maximum);
        }
    }

    private static bool HasUnzonedPlanarStripEntities(Brep body) => body.Tolerance > 0 &&
        body._faces.All(face => face.Plane is not null) &&
        body._vertices.All(vertex => vertex.Tolerance == 0) && body._edges.All(edge => edge.Tolerance == 0);

    private Brep WithPlanarStripEntityZones() =>
        new(Array.ConvertAll(_vertices, vertex => vertex with { Tolerance = Tolerance }),
            Array.ConvertAll(_edges, edge => edge with { Tolerance = Tolerance }), _loops, _faces, _shells, _regions,
            _authoredRadialUses, tolerance: Tolerance);

    private static void ValidatePlanarStripEndpoints(Brep first, Brep second, CancellationToken cancellationToken)
    {
        var secondSplits = ProtoTopologyManager.SplitLineEdgesAtVertices(first, second, cancellationToken);
        if (secondSplits.RelatedVertices.Count == 0)
            return;
        var firstSplits = ProtoTopologyManager.SplitLineEdgesAtVertices(secondSplits.Body, first, cancellationToken);
        if (firstSplits.RelatedVertices.Count != 0)
            ProtoTopologyManager.FindCoincidentLineEdges(firstSplits.Body, secondSplits.Body, cancellationToken,
                firstSplits, secondSplits, refuseUnresolvedShortPairs: true);
    }

    private static Brep? TryUnionCollapsedPlanarStrip(Brep first, Brep second, double band, CancellationToken cancellationToken)
    {
        if (first._faces.Any(face => face.Plane is null) || second._faces.Any(face => face.Plane is null))
            return null;
        try
        {
            var pairs = ProtoTopologyManager.FindCoincidentLineEdges(first, second, cancellationToken).ToArray();
            if (pairs is [var pair])
            {
                var edge = first.GetEdge(pair.First);
                var contact = new LineSegment3d(edge.Curve.Evaluate(edge.Interval.Min),
                    edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left));
                return IsShallowPlanarStripContact(first, second, band, cancellationToken, requireConvexOperands: true,
                    collapsedEdge: contact) ? Sew(first, second) : null;
            }
            return pairs.Length == 0 ? ImprintAndSew(first, second) ?? ImprintAndSew(second, first) : null;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        Brep? ImprintAndSew(Brep support, Brep crossing)
        {
            var split = ProtoTopologyManager.SplitLineEdgesAtVertices(crossing, support, cancellationToken);
            if (split.RelatedVertices is not [var a, var b] || a.Source == b.Source || a.Split == b.Split)
                return null;
            var candidates = crossing._edges.Where(edge =>
                (edge.StartVertex == a.Source && edge.EndVertex == b.Source ||
                 edge.StartVertex == b.Source && edge.EndVertex == a.Source) &&
                IsAffineBooleanEdge(edge.Curve)).Take(2).ToArray();
            if (candidates is not [var edge])
                return null;
            var guide = new LineSegment3d(edge.Curve.Evaluate(edge.Interval.Min),
                edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left));
            var (start, end) = edge.StartVertex == a.Source ? (a.Split, b.Split) : (b.Split, a.Split);
            if (!IsShallowPlanarStripContact(support, crossing, band, cancellationToken, requireConvexOperands: true,
                    collapsedEdge: guide) ||
                // A reciprocal pair identifies a distinct corner of the other operand, not one receiving wall.
                ProtoTopologyManager.SplitLineEdgesAtVertices(support, crossing, cancellationToken).RelatedVertices.Count != 0 ||
                ProtoTopologyManager.FindLineContactFace(split.Body, guide, start, end, band, cancellationToken) is not { Trim: ICurve3d trim } match)
                return null;

            // The two endpoint drops identify a single open ruling in the receiving face;
            // discard the sub-tolerance crossing cuts and retain only that shared boundary.
            var section = new LineSegment3d(split.Body.GetVertex(start).Point, split.Body.GetVertex(end).Point);
            var imprint = split.Body.InsertFaceSection(match.Face, new(section, new(0, 1), start, end)
                { Tolerance = split.Body.Tolerance }, trim, band, cancellationToken);
            return imprint.NewFace.HasValue ? Sew(imprint.Body, crossing) : null;
        }

        Brep? Sew(Brep support, Brep crossing)
        {
            // The entire overlap lies in the contact edge's zone. Keep both material regions and
            // share that edge while retaining each incident face's own planar UV trim.
            var sewn = BrepStitcher.StitchAdvanced([support, crossing], band,
                new(SplitEdgesAtVertices: false, ManifoldOnly: false));
            if (sewn.StitchedEdgeCount != 1 || sewn.Body.Faces.Length != support.Faces.Length + crossing.Faces.Length ||
                sewn.Body.Edges.Length != support.Edges.Length + crossing.Edges.Length - 1 ||
                sewn.Body.Vertices.Length != support.Vertices.Length + crossing.Vertices.Length - 2)
                return null;
            var result = sewn.Body.UpdateTolerancesAfterBoolean(cancellationToken).Body;
            return result.GetMaterialCensus() == (2, 0) && result.CheckBrep(BrepValidationLevel.Full,
                cancellationToken: cancellationToken).IsValid ? result : null;
        }
    }

    private static PlanarStripBoundary? ReadPlanarStripBoundary(Brep body, double band, CancellationToken cancellationToken)
    {
        if (body._faces.Length == 0 || body.GetMaterialCensus() != (1, 0))
            return null;

        var sides = ReadMaterialSides(body);
        var faces = new PlanarStripFace[sides.Length];
        var allPoints = new List<RoundedVector3d>();
        var roundoff = 0d;
        try
        {
            for (var i = 0; i < faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = body._faces[i];
                if (sides[i] is not { } side || face.Loops.IsEmpty || face.ProceduralBlend is not null ||
                    face.ProceduralSweep is not null || face.ScrewSweepDefinition is not null || face.DraftedSurface is not null ||
                    (face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0)) is not { } plane)
                    return null;
                var origin = new RoundedVector3d(plane.Origin);
                var u = new RoundedVector3d(plane.AxisU);
                var v = new RoundedVector3d(plane.AxisV);
                var normal = (u / u.ScaledLength()).Cross(v / v.ScaledLength());
                var length = normal.ScaledLength();
                if (!(length.Low > 0 && length.IsFinite))
                    return null;
                normal = normal / length * (side.IsReversed ? 1 : -1);
                var points = new List<RoundedVector3d>();
                foreach (var id in face.Loops)
                {
                    var loop = body.GetLoop(id);
                    if (loop.TrimCount < 3 || loop.TrimCount != loop.Edges.Length)
                        return null;
                    foreach (var use in loop.Edges)
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        var edge = body.GetEdge(use.Edge);
                        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
                            !(edge.Interval.Length is > 0 and < double.PositiveInfinity) ||
                            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spatial ||
                            BrepCurveGeometry.ReadExactAffineSpline(use.ParameterCurve, edge.Interval) is not { } trim ||
                            !IsAffineBooleanEdge(spatial) || !IsAffineBooleanEdge(trim) ||
                            !AddEnd(trim.ControlPoints[0], spatial.ControlPoints[0], body.GetVertex(start).Point) ||
                            !AddEnd(trim.ControlPoints[1], spatial.ControlPoints[1], body.GetVertex(end).Point))
                            return null;
                    }
                }
                faces[i] = new(origin, normal, [.. points]);
                allPoints.AddRange(points);

                bool AddEnd(Point3d uv, Point3d edgePoint, Point3d vertex)
                {
                    var alongU = u * uv.X;
                    var alongV = v * uv.Y;
                    var lifted = origin + alongU + alongV;
                    var scale = origin.ScaledLength().High + alongU.ScaledLength().High + alongV.ScaledLength().High +
                        Math.Max(edgePoint.MaximumMagnitude, vertex.MaximumMagnitude);
                    var limit = CertifiedGeometry.Gamma(64) * scale;
                    if (!(limit < band / 1024) ||
                        !((lifted - new RoundedVector3d(edgePoint)).ScaledLength().High <= limit) ||
                        !((lifted - new RoundedVector3d(vertex)).ScaledLength().High <= limit))
                        return false;
                    roundoff = Math.Max(roundoff, limit);
                    points.Add(lifted);
                    return true;
                }
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            // An input outside the affine proof keeps its ordinary Boolean path.
            return null;
        }
        return new(faces, allPoints.Distinct().ToArray(), roundoff);
    }

    private sealed record PlanarStripBoundary(PlanarStripFace[] Faces, RoundedVector3d[] Points, double Roundoff);

    private sealed record PlanarStripFace(RoundedVector3d Origin, RoundedVector3d Normal, RoundedVector3d[] Points)
    {
        public RoundedInterval Distance(RoundedVector3d point) => (point - Origin).Dot(Normal);
    }
}
