// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tolerance-based boundary relation in boolean/merge/coincident_edges.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct GrazingBoundaryEdge(BrepEdgeId Edge, BrepEdge Spatial, BrepTrim Trim);

    private static BooleanFaceClassification RelateGrazingFragments(BooleanFragmentBody first, BooleanFragmentBody second,
        ReadOnlySpan<ProtoEdgeId> sections, double tolerance, bool isPlanarStrip, CancellationToken cancellationToken)
    {
        if (!first.Locations.Contains(BooleanFaceLocation.Undetermined) &&
            !second.Locations.Contains(BooleanFaceLocation.Undetermined))
            return new(first, second);

        var mates = new Dictionary<BrepEdgeId, HashSet<BrepEdgeId>>();
        foreach (var section in sections)
            if (first.Imprint.Edges.TryGetValue((section, false), out var left) &&
                second.Imprint.Edges.TryGetValue((section, true), out var right))
            {
                if (!mates.TryGetValue(left, out var candidates))
                    mates.Add(left, candidates = []);
                candidates.Add(right);
            }

        var a = first.Locations.ToBuilder();
        var b = second.Locations.ToBuilder();
        var relatedPair = false;
        var relatedPlanarStrip = false;
        for (var i = 0; i < a.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (IsCoincident(a[i]) || first.MaterialSides[i] is not { } own ||
                ReadOpenBoundary(first.Body, own.Face) is not { } ring ||
                !mates.TryGetValue(ring[0].Edge, out var firstEdgeMates))
                continue;

            var matchingFaces = new HashSet<BrepFaceId>();
            foreach (var id in firstEdgeMates)
                foreach (var use in second.Body.GetRadialEdgeUses(id))
                    matchingFaces.Add(use.Face);
            (BrepFaceId Face, BooleanFaceLocation Location, bool IsPlanarStrip)? found = null;
            foreach (var id in matchingFaces)
            {
                var location = b[id.Index];
                if (IsCoincident(location) || a[i] != BooleanFaceLocation.Undetermined && location != BooleanFaceLocation.Undetermined ||
                    second.MaterialSides[id.Index] is not { } other ||
                    ReadOpenBoundary(second.Body, id) is not { } boundary || ring.Length != boundary.Length)
                    continue;
                var related = MatchesRing(ring, boundary, mates, tolerance / 4)
                    ? CertifyGrazingCoverage(first.Body, own, second.Body, other, tolerance, cancellationToken) : null;
                var planar = related is null && isPlanarStrip && a[i] == BooleanFaceLocation.Undetermined &&
                    location == BooleanFaceLocation.Undetermined &&
                    CertifyOpposedPlanarGrazingFaces(first.Body, own, second.Body, other, ring, boundary, mates, tolerance, cancellationToken);
                if (planar)
                    related = BooleanFaceLocation.OpposedBoundary;
                if (related is not { } relation)
                    continue;
                if (found.HasValue)
                {
                    found = null;
                    break;
                }
                found = (id, relation, planar);
            }
            if (found is { } match)
            {
                a[i] = b[match.Face.Index] = match.Location;
                relatedPair = true;
                relatedPlanarStrip |= match.IsPlanarStrip;
            }
        }
        return new(first with { Locations = a.ToImmutable() }, second with { Locations = b.ToImmutable() })
        {
            HasGrazingPair = relatedPair,
            HasOpposedPlanarStrip = relatedPlanarStrip,
        };
    }

    private static bool IsCoincident(BooleanFaceLocation location) =>
        location is BooleanFaceLocation.SameBoundary or BooleanFaceLocation.OpposedBoundary;

    private static GrazingBoundaryEdge[]? ReadOpenBoundary(Brep body, BrepFaceId id)
    {
        var face = body.GetFace(id);
        if (face.Loops.Length != 1)
            return null;
        var loop = body.GetLoop(face.Loops[0]);
        if (loop.TrimCount < 3)
            return null;
        var edges = new GrazingBoundaryEdge[loop.TrimCount];
        var vertices = new HashSet<BrepVertexId>();
        for (var i = 0; i < edges.Length; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } edge)
                return null;
            var spatial = body.GetEdge(edge);
            if (spatial.StartVertex is not { } start || spatial.EndVertex is not { } end ||
                start == end || !vertices.Add(trim.IsReversed ? end : start))
                return null;
            edges[i] = new(edge, spatial, trim);
        }
        return edges;
    }

    private static bool MatchesRing(GrazingBoundaryEdge[] a, GrazingBoundaryEdge[] b,
        Dictionary<BrepEdgeId, HashSet<BrepEdgeId>> mates, double tolerance,
        (PlanarSurface3d First, PlanarSurface3d Second)? planes = null)
    {
        for (var offset = 0; offset < b.Length; offset++)
            if (Matches(offset, reverse: false) || Matches(offset, reverse: true))
                return true;
        return false;

        bool Matches(int offset, bool reverse)
        {
            for (var i = 0; i < a.Length; i++)
            {
                var x = a[i];
                var y = b[(offset + (reverse ? b.Length - i : i)) % b.Length];
                if (!mates.TryGetValue(x.Edge, out var set) || !set.Contains(y.Edge))
                    return false;
                var first = BrepCurveGeometry.ReadExactAffineSpline(x.Spatial.Curve, x.Spatial.Interval);
                var second = BrepCurveGeometry.ReadExactAffineSpline(y.Spatial.Curve, y.Spatial.Interval);
                var reverseCurve = x.Trim.IsReversed ^ y.Trim.IsReversed ^ reverse;
                if (first is null || second is null ||
                    !first.FitsAlignedCurve(reverseCurve ? second.Reverse() : second, tolerance))
                    return false;
                if (planes is { } charts && (set.Count != 1 || !IsAffineBooleanEdge(first) || !IsAffineBooleanEdge(second) ||
                    !MatchPlanarGrazingTrims(x, y, charts.First, charts.Second, reverseCurve, tolerance)))
                    return false;
            }
            return true;
        }
    }

    private static bool MatchPlanarGrazingTrims(GrazingBoundaryEdge a, GrazingBoundaryEdge b, PlanarSurface3d left,
        PlanarSurface3d right, bool reversed, double tolerance)
    {
        if (BrepCurveGeometry.ReadExactAffineSpline(a.Trim.ParameterCurve, a.Spatial.Interval) is not { } first ||
            BrepCurveGeometry.ReadExactAffineSpline(b.Trim.ParameterCurve, b.Spatial.Interval) is not { } second ||
            !IsAffineBooleanEdge(first) || !IsAffineBooleanEdge(second))
            return false;

        // Affine lifts differ by an affine vector, so the two endpoint distances bound the entire paired trims.
        var start = Lift(left, first.ControlPoints[0]) - Lift(right, reversed ? second.ControlPoints[^1] : second.ControlPoints[0]);
        var end = Lift(left, first.ControlPoints[^1]) - Lift(right, reversed ? second.ControlPoints[0] : second.ControlPoints[^1]);
        return start.ScaledLength().High <= tolerance && end.ScaledLength().High <= tolerance;

        static RoundedVector3d Lift(PlanarSurface3d plane, Point3d uv) =>
            new RoundedVector3d(plane.Origin) + new RoundedVector3d(plane.AxisU) * uv.X + new RoundedVector3d(plane.AxisV) * uv.Y;
    }

    private static bool CertifyOpposedPlanarGrazingFaces(Brep first, BrepFaceUse a, Brep second, BrepFaceUse b,
        GrazingBoundaryEdge[] ring, GrazingBoundaryEdge[] boundary, Dictionary<BrepEdgeId, HashSet<BrepEdgeId>> mates,
        double tolerance, CancellationToken cancellationToken)
    {
        var left = first.GetFace(a.Face);
        var right = second.GetFace(b.Face);
        if (left.ProceduralBlend is not null || right.ProceduralBlend is not null ||
            left.ProceduralSweep is not null || right.ProceduralSweep is not null ||
            left.ScrewSweepDefinition is not null || right.ScrewSweepDefinition is not null ||
            left.DraftedSurface is not null || right.DraftedSurface is not null ||
            (left.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(left.Surface, relativeTolerance: 0)) is not { } planeA ||
            (right.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(right.Surface, relativeTolerance: 0)) is not { } planeB ||
            !planeA.TryGetCertifiedNormal(default, out var one, a.IsReversed) ||
            !planeB.TryGetCertifiedNormal(default, out var two, b.IsReversed))
            return false;
        var alignment = CertifiedGeometry.DotUnitVectors(one.Direction, two.Direction, one.ErrorBound, two.ErrorBound);
        if (!(alignment.Value + alignment.ErrorBound < -.5 && alignment.Value - alignment.ErrorBound > -1))
            return false;

        // The paired affine trims bound the distance from each patch to the other supporting plane.
        // Signed distance to a plane is affine and reaches its extrema on the polygon boundary.
        return MatchesRing(ring, boundary, mates, tolerance, (planeA, planeB)) &&
            first.CertifyFaceTrimLifts(left, tolerance, cancellationToken, requireExact: true) &&
            second.CertifyFaceTrimLifts(right, tolerance, cancellationToken, requireExact: true);
    }

    private static BooleanFaceLocation? CertifyGrazingCoverage(Brep first, BrepFaceUse a, Brep second, BrepFaceUse b,
        double tolerance, CancellationToken cancellationToken)
    {
        var left = first.GetFace(a.Face);
        var right = second.GetFace(b.Face);
        var planeA = left.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(left.Surface, relativeTolerance: 0);
        var planeB = right.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(right.Surface, relativeTolerance: 0);
        if ((planeA ?? planeB) is not { } plane || planeA is not null && planeB is not null ||
            !plane.TryGetCertifiedNormal(default, out var normal))
            return null;
        var windowA = new FaceUvRegion(first, left).Domain;
        var windowB = new FaceUvRegion(second, right).Domain;
        if (!left.Surface.TryGetCertifiedPieceBounds(windowA, out var boundsA) ||
            !right.Surface.TryGetCertifiedPieceBounds(windowB, out var boundsB))
            return null;

        // The paired loops supply a pointwise homotopy in projection. Outside the common
        // projected interior, any point in one patch lies within the homotopy's boundary strip.
        // The support height budget plus the paired edge and trim lift budgets covers both directions.
        var axis = new RoundedVector3d(normal.Direction);
        var drift = (Height(boundsA, axis) - Height(boundsB, axis)) / axis.ScaledLength();
        if (!(drift.Magnitude <= tolerance / 2) ||
            !(planeA is null ? SurfaceIntersections.CertifyInjectiveProjection(left.Surface, windowA, normal.Direction)
                : SurfaceIntersections.CertifyInjectiveProjection(right.Surface, windowB, normal.Direction)) ||
            !first.CertifyFaceTrimLifts(left, tolerance / 8, cancellationToken, requireExact: true) ||
            !second.CertifyFaceTrimLifts(right, tolerance / 8, cancellationToken, requireExact: true) ||
            !first.TryGetFaceNormalAtUv(a, windowA.Midpoint, out var one) ||
            !second.TryGetFaceNormalAtUv(b, windowB.Midpoint, out var two))
            return null;
        var alignment = CertifiedGeometry.DotUnitVectors(one.Direction, two.Direction, one.ErrorBound, two.ErrorBound);
        return alignment.Value - alignment.ErrorBound > .5 ? BooleanFaceLocation.SameBoundary :
            alignment.Value + alignment.ErrorBound < -.5 ? BooleanFaceLocation.OpposedBoundary : null;

        RoundedInterval Height(Bounds3d box, RoundedVector3d direction) =>
            (new RoundedVector3d(new(box.Min.X, box.Max.X), new(box.Min.Y, box.Max.Y), new(box.Min.Z, box.Max.Z)) -
                new RoundedVector3d(plane.Origin)).Dot(direction);
    }

    private Brep FitBooleanEndpointRoundoff(CancellationToken cancellationToken)
    {
        var gaps = RunToleranceGapPass(update: false, BrepToleranceScope.Body, cancellationToken, exactEntityZone: Tolerance).Report;
        BrepVertex[]? vertices = null;
        foreach (var gap in gaps.Issues)
        {
            if (gap.Vertex is not { } vertex)
                continue;
            var current = (vertices ?? _vertices)[vertex.Index];
            var allowance = Math.Min(Tolerance / 32, CertifiedGeometry.Gamma(64) * current.Point.MaximumMagnitude);
            if (!(gap.Distance <= allowance))
                continue;
            vertices ??= (BrepVertex[])_vertices.Clone();
            vertices[vertex.Index] = current with { Tolerance = Math.Max(current.Tolerance, Math.BitIncrement(2 * gap.Distance)) };
        }
        return vertices is null ? this : new(vertices, _edges, _loops, _faces, _shells, _regions,
            _authoredRadialUses, tolerance: Tolerance);
    }
}
