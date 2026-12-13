// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the six-sector classification and straight round ends in blend_corner/separate_ends.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record PostFootSeparateEnd(BrepEdgeId Guide, BrepFaceId Floor, BrepFaceId Wall,
        BrepEdgeId OpeningRim, BrepFaceId OpeningWall, StraightRoundPatch Patch,
        BSplineCurve OpeningParameters, Bounds2d OpeningDomain)
    {
        internal BrepVertexId? ConsumedRimEnd { get; init; }
    }

    internal sealed record PostFootSeparateEnds(BrepVertexId Corner, BrepEdgeId OpeningCorner,
        BrepEdgeId[] PostCorner, PostFootSeparateEnd First, PostFootSeparateEnd Second);

    private readonly record struct PostFootRay(BrepEdgeId Id, BrepVertexId End, Vector3d Direction, double Length);

    // Detached preparation for the orthogonal through cut at a shared concave corner.
    // Proves the retained rail placements, a common upper contact, and different cap owners.
    internal bool TryPreparePostFootSeparateEnds(BrepEdgeRound first, BrepEdgeRound second, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out PostFootSeparateEnds? result) =>
        TryPreparePostFootEndGeometry(first, second, tolerance, token, measureRimLimit: false, out result, out _);

    private bool TryPreparePostFootEndGeometry(BrepEdgeRound first, BrepEdgeRound second, double tolerance,
        CancellationToken token, bool measureRimLimit, [NotNullWhen(true)] out PostFootSeparateEnds? result,
        out (double Radius, BrepEdgeId Edge, bool Placed) fit) =>
        TryPreparePostFootEndGeometryCore(first, second, tolerance, token, measureRimLimit, measureResolution: false, out result, out fit);

    private bool TryPreparePostFootEndGeometryCore(BrepEdgeRound first, BrepEdgeRound second, double tolerance,
        CancellationToken token, bool measureRimLimit, bool measureResolution, [NotNullWhen(true)] out PostFootSeparateEnds? result,
        out (double Radius, BrepEdgeId Edge, bool Placed) fit)
    {
        result = null;
        fit = default;
        token.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || first.Edge == second.Edge || measureResolution && !measureRimLimit ||
            !(first.Radius > tolerance && double.IsFinite(first.Radius)) || first.Radius != second.Radius)
            return false;

        try
        {
            var a = GetEdge(first.Edge);
            var b = GetEdge(second.Edge);
            if (a.StartVertex is not { } a0 || a.EndVertex is not { } a1 ||
                b.StartVertex is not { } b0 || b.EndVertex is not { } b1 ||
                new[] { a0, a1 }.Intersect([b0, b1]).ToArray() is not [var corner] ||
                !TryReadPostFootFan(corner, first.Edge, token, out var sectors))
                return false;

            var incident = sectors.Keys.SelectMany(pair => new[] { pair.First, pair.Second }).Distinct().ToArray();
            if (incident.Length != 6 || !incident.Contains(second.Edge))
                return false;
            var rays = new Dictionary<BrepEdgeId, PostFootRay>();
            foreach (var id in incident)
            {
                if (!TryReadPostFootRay(id, corner, tolerance, token, out var ray))
                    return false;
                rays.Add(id, ray);
            }

            var u = rays[first.Edge];
            var v = rays[second.Edge];
            const double classificationAngle = 1e-8;
            var roundoff = CertifiedGeometry.Gamma(64);
            if (!u.Direction.Cross(v.Direction).TryNormalizeDirection(out var vertical) ||
                Math.Abs(u.Direction.Dot(v.Direction)) > roundoff ||
                GetEdgeConvexityAtVertex(u.Id, corner, classificationAngle) is not false ||
                GetEdgeConvexityAtVertex(v.Id, corner, classificationAngle) is not false ||
                !TryMatch(u.Direction.Scale(-1), out var backU) ||
                !TryMatch(v.Direction.Scale(-1), out var backV) ||
                !TryMatch(vertical, out var top) || !TryMatch(vertical.Scale(-1), out var bottom))
                return false;
            if (GetEdgeConvexityAtVertex(top.Id, corner, classificationAngle) is not true)
                (top, bottom) = (bottom, top);
            if (GetEdgeConvexityAtVertex(top.Id, corner, classificationAngle) is not true ||
                GetEdgeConvexityAtVertex(bottom.Id, corner, classificationAngle) is not false)
                return false;
            var exterior = _regions.SingleOrDefault(region => region.IsExterior);
            if (exterior is null)
                return false;

            var at = GetVertex(corner).Point;
            var wallU = sectors[PostFootPair(u.Id, top.Id)];
            var wallV = sectors[PostFootPair(v.Id, top.Id)];
            var radius = first.Radius;
            var limitingGuide = first.Edge.Index < second.Edge.Index ? first.Edge : second.Edge;
            var placedFit = false;
            // This measurement-only path reads the physical support limit before testing the
            // original model's section resolution. Ordinary construction keeps its full margin.
            var margin = 8 * (measureResolution ? tolerance : Math.Max(tolerance, Tolerance));
            var keepBackU = !measureRimLimit && backU.Length > radius + margin;
            var keepBackV = !measureRimLimit && backV.Length > radius + margin;
            if (!keepBackU || !keepBackV)
            {
                if (TryReadWholeRimWidth(backU, out var widthU) && TryReadWholeRimWidth(backV, out var widthV))
                {
                    var limit = Math.Min(widthU, widthV);
                    if (measureRimLimit ? limit >= radius : limit != radius)
                        return false;
                    radius = limit;
                    keepBackU = widthU > radius + margin;
                    keepBackV = widthV > radius + margin;
                    if (!keepBackU && widthU != radius || !keepBackV && widthV != radius)
                        return false;
                    // Each guide meets the opening rim opposite the other guide's direction.
                    if (widthU != widthV)
                        limitingGuide = widthU < widthV ? v.Id : u.Id;
                }
                else if (measureRimLimit && !measureResolution && TryMeasurePlacedPostFootRimFit(corner, (u.Id, backV), (v.Id, backU), radius,
                             margin, tolerance, token, out var placed))
                {
                    (radius, limitingGuide) = placed;
                    keepBackU = keepBackV = placedFit = true;
                }
                else
                    return false;
            }
            var room = radius + margin;
            if (!(u.Length > room && v.Length > room) ||
                !TryReadPostFootUpperReach(corner, top, wallU.Face, wallV.Face, room, tolerance, token, out var heldPost) ||
                !TryMakeEnd(u, backV, wallU, keepBackV, out var firstEnd) ||
                !TryMakeEnd(v, backU, wallV, keepBackU, out var secondEnd) ||
                firstEnd.OpeningWall == secondEnd.OpeningWall ||
                firstEnd.Patch.SecondRail.Start.OffsetFrom(secondEnd.Patch.SecondRail.Start).Length > tolerance)
                return false;
            result = new(corner, bottom.Id, heldPost, firstEnd, secondEnd);
            if (measureRimLimit)
                fit = (radius, limitingGuide, placedFit);
            return true;

            bool TryMatch(Vector3d direction, out PostFootRay match)
            {
                match = default;
                if (rays.Values.Where(ray => ray.Direction.Subtract(direction).Length <= roundoff).ToArray() is not [var found])
                    return false;
                match = found;
                return true;
            }

            bool TryReadWholeRimWidth(PostFootRay rim, out double width)
            {
                width = default;
                var end = GetVertex(rim.End).Point;
                if (!TryReadPostFootCardinal(rim.Direction, out var axis))
                    return false;

                // The exact width comes from the original world coordinates and both spatial
                // endpoints of the authored rim clock.
                var (span, residual) = FloatingPointExpansion.AddWithResidual(axis.Read(end), -axis.Read(at));
                var edge = GetEdge(rim.Id);
                var alongClock = edge.StartVertex == corner;
                if (!(span > tolerance && double.IsFinite(span)) || residual != 0 || end.OffsetFrom(at) != rim.Direction.Scale(span) ||
                    edge.Curve.Evaluate(alongClock ? edge.Interval.Min : edge.Interval.Max) != at ||
                    edge.Curve.Evaluate(alongClock ? edge.Interval.Max : edge.Interval.Min) != end)
                    return false;
                width = span;
                return true;
            }

            bool TryMakeEnd(PostFootRay guide, PostFootRay rim, BrepFaceUse wall, bool keepRim,
                [NotNullWhen(true)] out PostFootSeparateEnd? end)
            {
                end = null;
                if (!sectors.TryGetValue(PostFootPair(guide.Id, rim.Id), out var floor) ||
                    !sectors.TryGetValue(PostFootPair(rim.Id, bottom.Id), out var cap) ||
                    !ReadPlane(floor, top.Direction, out var floorPlane) ||
                    !ReadPlane(wall, rim.Direction, out var wallPlane) ||
                    !ReadPlane(cap, guide.Direction.Scale(-1), out var capPlane) ||
                    floor.Face == wall.Face || floor.Face == cap.Face || wall.Face == cap.Face ||
                    !ExactRoundBuilder.TryCreateStraightRound(
                        new(floorPlane, Math.CopySign(radius, floorPlane.Normal.Dot(top.Direction))),
                        new(wallPlane, Math.CopySign(radius, wallPlane.Normal.Dot(rim.Direction))),
                        at, GetVertex(guide.End).Point, out var patch, tolerance))
                    return false;
                if (patch.FirstRail.Start.OffsetFrom(at.Along(rim.Direction, radius)).Length > tolerance ||
                    patch.SecondRail.Start.OffsetFrom(at.Along(top.Direction, radius)).Length > tolerance ||
                    !keepRim && patch.FirstRail.Start != GetVertex(rim.End).Point ||
                    !StaysOnOwner(floor.Face, patch.FirstRail) || !StaysOnOwner(wall.Face, patch.SecondRail))
                    return false;

                var support = GetFace(cap.Face);
                if (support.ModeledDomain is not { } domain || support.SurfaceLabel is not null ||
                    support.ProceduralBlend is not null || support.ProceduralSweep is not null ||
                    support.ScrewSweepDefinition is not null || support.DraftedSurface is not null ||
                    support.NativeScrewProvenance is not null)
                    return false;
                var rib = patch.Surface.CreateIsoCurveAtU(patch.Surface.ActiveSurfaceBounds.U.Min);
                var controls = new Point3d[rib.ControlPoints.Length];
                for (var i = 0; i < controls.Length; i++)
                {
                    var uv = capPlane.GetParameters(rib.ControlPoints[i]);
                    domain = domain.Include(uv);
                    controls[i] = new(uv.X, uv.Y, 0);
                }
                var parameters = BSplineCurve.FromControlNet(rib.Degree, controls, rib.Knots, rib.Weights);
                if (!rib.TryBoundLiftGap(parameters, capPlane.CreatePatch(domain), out var bound,
                        resolution: tolerance / 16, sufficientBound: tolerance, cancellationToken: token) || bound > tolerance)
                    return false;
                end = new(guide.Id, floor.Face, wall.Face, rim.Id, cap.Face, patch, parameters, domain)
                    { ConsumedRimEnd = keepRim ? null : rim.End };
                return true;
            }

            bool ReadPlane(BrepFaceUse material, Vector3d expected, [NotNullWhen(true)] out PlanarSurface3d? plane)
            {
                plane = GetFace(material.Face).Plane;
                if (plane is null)
                    return false;
                // A face use points into its region. The walk uses the material side;
                // the rail geometry needs the opposite normal of the exterior side.
                var outward = ReadOutwardFaceUse(material.Face);
                if (outward == material)
                    return false;
                var hasExteriorSide = false;
                foreach (var shell in exterior.Shells)
                    hasExteriorSide |= GetShell(shell).Faces.Contains(outward);
                var normal = outward.IsReversed ? plane.Normal.Scale(-1) : plane.Normal;
                var delta = at.OffsetFrom(plane.Origin);
                var scale = delta.Length;
                return hasExteriorSide && double.IsFinite(scale) && normal.Subtract(expected).Length <= roundoff &&
                    Math.Abs(delta.Dot(normal)) <= roundoff * scale;
            }

            bool StaysOnOwner(BrepFaceId face, LineSegment3d rail)
            {
                if (!TryClassifyFaceCurve(face, rail, new(0, 1), out var classification, tolerance, token) ||
                    classification.Intervals.IsEmpty)
                    return false;
                foreach (var interval in classification.Intervals)
                    if (interval.Midpoint.Classification.Location != BrepFacePointLocation.Interior)
                        return false;
                return true;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or
                                      KeyNotFoundException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadPostFootFan(BrepVertexId corner, BrepEdgeId first, CancellationToken token,
        out Dictionary<(BrepEdgeId First, BrepEdgeId Second), BrepFaceUse> sectors)
    {
        sectors = [];
        if (!TryReadFanStarts(corner, token, out var starts) ||
            !TryReadMaterialPair(first, out var left, out var right) ||
            starts.Where(item => item.Edge == first && (item.Side == left || item.Side == right)).ToArray() is not [var start])
            return false;

        var current = start;
        var followed = new HashSet<BrepEdgeId>();
        do
        {
            token.ThrowIfCancellationRequested();
            if (followed.Count == 6 || !followed.Add(current.Edge) || !starts.Contains(current))
                return false;
            var loop = GetLoop(GetFace(current.Use.Face).Loops[current.Use.LoopIndex]);
            var before = (current.Use.TrimIndex + (current.Side.IsReversed ? 1 : loop.TrimCount - 1)) % loop.TrimCount;
            var incoming = loop.GetTrim(before);
            var reversed = incoming.IsReversed != current.Side.IsReversed;
            if (incoming.Edge is not { } edge || ReadEndpoint(edge, !reversed) != corner ||
                !TryReadMaterialPair(edge, out left, out right) ||
                !sectors.TryAdd(PostFootPair(current.Edge, edge), current.Side))
                return false;
            var radial = ReadRadialSector(new(current.Use.Face, current.Use.LoopIndex, before, incoming.IsReversed), current.Side);
            if (radial.Opposite is not { } opposite ||
                !(current.Side == left && radial.Side == right || current.Side == right && radial.Side == left))
                return false;
            current = (opposite, radial.Side, edge, !reversed);
        } while (current != start);

        return followed.Count == 6 && starts.All(item => followed.Contains(item.Edge));

        bool TryReadMaterialPair(BrepEdgeId edge, out BrepFaceUse a, out BrepFaceUse b)
        {
            a = b = default;
            return GetRadialEdgeUses(edge) is [var firstUse, var secondUse] && firstUse.Face != secondUse.Face &&
                TryReadRadialFaceSides(firstUse.Face, secondUse.Face, out a, out b, requireMaterial: true);
        }
    }

    private bool TryReadPostFootRay(BrepEdgeId id, BrepVertexId start, double tolerance, CancellationToken token,
        out PostFootRay ray)
    {
        ray = default;
        var edge = GetEdge(id);
        var end = edge.StartVertex == start ? edge.EndVertex : edge.EndVertex == start ? edge.StartVertex : null;
        if (end is not { } vertex || vertex == start || !(edge.Interval.Length > 0) ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                { Degree: 1, ControlPoints.Length: 2 } spline ||
            GetRadialEdgeUses(id) is not [var first, var second] || first.Face == second.Face ||
            !HasPairedTrim(first) || !HasPairedTrim(second) ||
            !TryBoundEdgeTrimGap(id, tolerance, out _, token))
            return false;
        var at = GetVertex(start).Point;
        var over = GetVertex(vertex).Point;
        if (!over.OffsetFrom(at).TryGetLengthAndDirection(out var length, out var direction))
            return false;
        var forward = edge.StartVertex == start;
        var (a, b) = forward ? (at, over) : (over, at);
        var carrier = spline.ControlPoints[1].OffsetFrom(spline.ControlPoints[0]).Scale(forward ? 1 : -1);
        if (spline.ControlPoints[0].OffsetFrom(a).Length > tolerance ||
            spline.ControlPoints[1].OffsetFrom(b).Length > tolerance ||
            !carrier.TryGetLengthAndDirection(out var curveLength, out var curveDirection) ||
            curveDirection.Subtract(direction).Length > CertifiedGeometry.Gamma(64))
            return false;
        ray = new(id, vertex, curveDirection, Math.Min(length, curveLength));
        return true;

        bool HasPairedTrim(BrepEdgeUseReference use)
        {
            var face = GetFace(use.Face);
            var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            return trim.Edge == id && trim.ParameterCurve is not null;
        }
    }

    private bool TryReadPostFootUpperReach(BrepVertexId corner, PostFootRay post, BrepFaceId a, BrepFaceId b,
        double required, double tolerance, CancellationToken token, out BrepEdgeId[] chain)
    {
        chain = [];
        var edges = new List<BrepEdgeId> { post.Id };
        var at = GetVertex(corner).Point;
        var cursor = post;
        var station = post.Length;
        var roundoff = CertifiedGeometry.Gamma(64);
        while (station <= required)
        {
            token.ThrowIfCancellationRequested();
            var incident = Enumerable.Range(0, Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
                id != cursor.Id && (GetEdge(id).StartVertex == cursor.End || GetEdge(id).EndVertex == cursor.End)).ToArray();
            if (incident is not [var next] || edges.Contains(next) ||
                GetRadialEdgeUses(next) is not [var left, var right] || PostFootPairFace(left.Face, right.Face) != PostFootPairFace(a, b) ||
                !TryReadPostFootRay(next, cursor.End, tolerance, token, out var run) ||
                run.Direction.Subtract(post.Direction).Length > roundoff)
                return false;
            var offset = GetVertex(run.End).Point.OffsetFrom(at);
            var target = offset.Dot(post.Direction);
            var magnitude = offset.Length;
            if (!(target > station && double.IsFinite(magnitude)) || offset.Cross(post.Direction).Length > roundoff * magnitude)
                return false;
            edges.Add(next);
            cursor = run;
            station = target;
        }
        chain = [.. edges];
        return true;
    }

    private static (BrepEdgeId First, BrepEdgeId Second) PostFootPair(BrepEdgeId a, BrepEdgeId b) =>
        a.Index < b.Index ? (a, b) : (b, a);

    private static (BrepFaceId First, BrepFaceId Second) PostFootPairFace(BrepFaceId a, BrepFaceId b) =>
        a.Index < b.Index ? (a, b) : (b, a);
}
