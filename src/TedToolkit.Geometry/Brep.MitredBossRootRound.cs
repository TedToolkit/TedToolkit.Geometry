// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rectangular boss mitres in solidcore-ops/tests/blend.rs (#16897).

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record MitredBossSite(BrepFaceId Plate, BrepLoopId Root, MitredBossArm[] Arms);
    private sealed record MitredBossArm(BrepEdgeUse Rim, BrepFaceId Wall, BrepVertexId Root, BrepEdgeId Upright,
        ParameterInterval Held, Point3d WallContact, Point3d PlateContact, StraightRoundPatch Round);
    private sealed record MitredBossJoint(BSplineCurve Spatial, BSplineCurve Earlier, BSplineCurve Later);

    internal bool TryRoundMitredRectangularBossRoot(ReadOnlySpan<BrepEdgeRound> rounds, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId[] made)
    {
        result = null;
        made = [];
        token.ThrowIfCancellationRequested();
        if (rounds.Length != 4 ||
            (Faces.Length, Edges.Length, Vertices.Length, Loops.Length, Shells.Length, Regions.Length) != (11, 24, 16, 12, 2, 2) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0) || !(tolerance > 0 && double.IsFinite(tolerance)))
            return false;
        var radius = rounds[0].Radius;
        var reach = Math.Min(Math.Min(tolerance, Tolerance), radius * 1e-8);
        if (!(reach > 0 && radius > tolerance && double.IsFinite(radius)))
            return false;
        var selected = new HashSet<BrepEdgeId>();
        foreach (var round in rounds)
            if (round.Edge.Index < 0 || round.Edge.Index >= Edges.Length || round.Radius != radius || !selected.Add(round.Edge))
                return false;

        try
        {
            if (!TryReadSweptBossRoot(selected, radius, reach, out var plate, out var root, out var axis) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !CheckOutwardSolid(cancellationToken: token).IsOutward ||
                !TryPrepareMitredBossRoot(plate, root, axis, radius, reach, token, out var site))
                return false;
            return TryAssembleMitredBossRoot(site, radius, reach, token, out result, out made);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryPrepareMitredBossRoot(BrepFaceId plate, BrepLoopId root, Vector3d axis, double radius,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out MitredBossSite? site)
    {
        site = null;
        var rims = GetLoop(root).Edges.ToArray();
        var vertices = new BrepVertexId[rims.Length];
        var walls = new BrepFaceId[rims.Length];
        var planes = new PlanarSurface3d[rims.Length];
        var top = new BrepVertexId[rims.Length];
        var upright = new BrepEdgeId[rims.Length];
        var platePlane = OutwardPlane(plate);
        var angular = CertifiedGeometry.Gamma(96);
        if (platePlane.Normal.Subtract(axis).Length > angular)
            return false;
        for (var i = 0; i < rims.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var use = rims[i];
            var edge = GetEdge(use.Edge);
            var from = use.IsReversed ? edge.EndVertex : edge.StartVertex;
            if (from is not { } corner || GetVertex(corner).MassAttribute.HasValue ||
                edge is not { CurveLabel: null, MassAttribute: null, IsNativeBareLine: null } ||
                !IsMitredBossStraight(edge) || !ProvesTwoOwnerTrims(use.Edge, tolerance, token) ||
                GetRadialEdgeUses(use.Edge) is not [var a, var b] || (a.Face == plate) == (b.Face == plate))
                return false;
            vertices[i] = corner;
            walls[i] = a.Face == plate ? b.Face : a.Face;
            planes[i] = OutwardPlane(walls[i]);
            if (Math.Abs(planes[i].Normal.Dot(axis)) > angular)
                return false;
        }
        if (vertices.Distinct().Count() != 4 || walls.Distinct().Count() != 4)
            return false;

        var arms = new MitredBossArm[rims.Length];
        for (var i = 0; i < arms.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var next = (i + 1) % arms.Length;
            var prior = (i + arms.Length - 1) % arms.Length;
            var rootCorner = vertices[i];
            var at = GetVertex(rootCorner).Point;
            var finish = GetVertex(vertices[next]).Point;
            if (!TryOppositeVertex(rims[i].Edge, rootCorner, out var end) || end != vertices[next] ||
                !finish.OffsetFrom(at).TryNormalizeDirection(out var along) ||
                Math.Abs(along.Dot(planes[i].Normal)) > angular || Math.Abs(along.Dot(axis)) > angular ||
                Math.Abs(planes[prior].Normal.Dot(planes[i].Normal)) > angular ||
                GetFaceEdgeIds(walls[i]).Intersect(GetFaceEdgeIds(walls[prior]))
                    .Where(id => TryOppositeVertex(id, rootCorner, out _)).ToArray() is not [var id] ||
                !TryOppositeVertex(id, rootCorner, out top[i]) || !ProvesTwoOwnerTrims(id, tolerance, token))
                return false;

            var vertical = GetEdge(id);
            if (!IsMitredBossStraight(vertical))
                return false;
            var rise = GetVertex(top[i]).Point.OffsetFrom(at);
            var height = rise.Dot(axis);
            if (!(height > radius + 8 * tolerance) || rise.Subtract(axis.Scale(height)).Length > tolerance / 16)
                return false;
            var rootFirst = vertical.StartVertex == rootCorner;
            var station = vertical.Interval.Evaluate(rootFirst ? radius / height : 1 - radius / height);
            if (!(vertical.Interval.Min < station && station < vertical.Interval.Max) ||
                !ExactRoundBuilder.TryCreateStraightRound(new(platePlane, radius), new(planes[i], radius),
                    at.Along(along, -radius), finish.Along(along, radius), out var patch, tolerance))
                return false;
            var held = rootFirst ? new ParameterInterval(station, vertical.Interval.Max) : new(vertical.Interval.Min, station);
            upright[i] = id;
            arms[i] = new(rims[i], walls[i], rootCorner, id, held, vertical.Curve.Evaluate(station),
                at.Along(planes[i].Normal.Add(planes[prior].Normal), radius), patch);
        }
        if (top.Distinct().Count() != 4 || upright.Distinct().Count() != 4 || !ProveTop())
            return false;
        site = new(plate, root, arms);
        return true;

        bool ProveTop()
        {
            BrepFaceId? topCap = null;
            for (var i = 0; i < arms.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var next = (i + 1) % arms.Length;
                var wallEdges = GetFaceEdgeIds(walls[i]);
                var roof = wallEdges.Where(edge => TryOppositeVertex(edge, top[i], out var last) && last == top[next]).ToArray();
                if (roof is not [var id] || wallEdges.Length != 4 ||
                    !new HashSet<BrepEdgeId>(wallEdges).SetEquals([rims[i].Edge, upright[i], upright[next], id]) ||
                    GetRadialEdgeUses(id) is not [var a, var b] || (a.Face == walls[i]) == (b.Face == walls[i]))
                    return false;
                var cap = a.Face == walls[i] ? b.Face : a.Face;
                if (cap == plate || walls.Contains(cap) || topCap is { } previous && previous != cap ||
                    OutwardPlane(cap).Normal.Subtract(axis).Length > angular)
                    return false;
                topCap = cap;
            }
            return true;
        }

        PlanarSurface3d OutwardPlane(BrepFaceId face)
        {
            var plane = GetFace(face).Plane!;
            return ReadOutwardFaceUse(face).IsReversed ? plane.SwapParameterAxes() : plane;
        }
    }

    private bool TryAssembleMitredBossRoot(MitredBossSite site, double radius, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId[] made)
    {
        result = null;
        made = [];
        var arms = site.Arms;
        var vertices = new BrepVertex[Vertices.Length + 4];
        var edges = new BrepEdge[Edges.Length + 8];
        var faces = new BrepFace[Faces.Length + 4];
        var loops = new BrepLoop[Loops.Length + 4];
        Vertices.CopyTo(vertices);
        Edges.CopyTo(edges);
        Faces.CopyTo(faces);
        Loops.CopyTo(loops);
        var corners = Enumerable.Range(Vertices.Length, 4).Select(index => new BrepVertexId(index)).ToArray();
        var rail = Enumerable.Range(Edges.Length, 4).Select(index => new BrepEdgeId(index)).ToArray();
        var seam = Enumerable.Range(Edges.Length + 4, 4).Select(index => new BrepEdgeId(index)).ToArray();
        var added = Enumerable.Range(Faces.Length, 4).Select(index => new BrepFaceId(index)).ToArray();
        var clip = new Dictionary<BrepEdgeId, ParameterInterval>();
        var joints = new MitredBossJoint[4];
        for (var i = 0; i < arms.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var arm = arms[i];
            var earlier = arms[(i + arms.Length - 1) % arms.Length];
            var before = GetEdge(arm.Upright);
            vertices[arm.Root.Index] = GetVertex(arm.Root) with { Point = arm.WallContact };
            vertices[corners[i].Index] = new(arm.PlateContact);
            edges[arm.Upright.Index] = (before with { Interval = arm.Held })
                .WithNativeCarrier(before.IsNativeBareLine, before.NativeLineBasis);
            clip.Add(arm.Upright, arm.Held);
            var priorDomain = earlier.Round.Surface.ActiveSurfaceBounds.U;
            var nearDomain = arm.Round.Surface.ActiveSurfaceBounds.U;
            joints[i] = CreateMitredBossJoint(arm, GetVertex(arm.Root).Point,
                priorDomain.Max - radius, priorDomain.Max, nearDomain.Min + radius, nearDomain.Min);
            edges[seam[i].Index] = new(joints[i].Spatial, new(0, 1), arm.Root, corners[i]);
        }

        var plateTrims = new BrepTrim[4];
        for (var i = 0; i < arms.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var arm = arms[i];
            var next = (i + 1) % arms.Length;
            var form = arm.Round.Surface;
            var domain = form.ActiveSurfaceBounds.U;
            var wallClock = new ParameterInterval(domain.Min + radius, domain.Max - radius);
            if (!(wallClock.Min < wallClock.Max))
                return false;
            var baseRail = form.CreateIsoCurveAtV(0);
            var upperRail = form.CreateIsoCurveAtV(1, wallClock);
            edges[rail[i].Index] = new(baseRail, domain, corners[i], corners[next]);
            var old = GetEdge(arm.Rim.Edge);
            edges[arm.Rim.Edge.Index] = new(upperRail, wallClock, arm.Root, arms[next].Root)
            {
                Tolerance = old.Tolerance,
                RayTraversalIsReversed = old.RayTraversalIsReversed ^ arm.Rim.IsReversed,
            };
            if (!TryProjectMitredBossTrim(site.Plate, baseRail, tolerance, out var plateTrim) ||
                !TryProjectMitredBossTrim(arm.Wall, upperRail, tolerance, out var wallTrim))
                return false;
            plateTrims[i] = new(rail[i], null, false, plateTrim);
            var wallLoop = GetFace(arm.Wall).Loops[0];
            var outline = GetLoop(wallLoop);
            var retained = new BrepTrim[outline.TrimCount];
            for (var j = 0; j < retained.Length; j++)
            {
                var use = outline.GetTrim(j);
                if (use.Edge is not { } id)
                    return false;
                if (id == arm.Rim.Edge)
                    retained[j] = use with { ParameterCurve = wallTrim, IsReversed = use.IsReversed ^ arm.Rim.IsReversed };
                else if (clip.TryGetValue(id, out var clock))
                {
                    var authored = use.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : use.ParameterCurve;
                    retained[j] = use with { ParameterCurve = new BoundedUvCurve(authored, clock) };
                }
                else
                    retained[j] = use;
            }
            loops[wallLoop.Index] = new(retained);
            var newLoop = new BrepLoopId(Loops.Length + i);
            loops[newLoop.Index] = new BrepLoop(new BrepEdgeUse[]
            {
                new(rail[i], false, MitredBossRailTrim(domain, 0)), new(seam[next], true, joints[next].Earlier),
                new(arm.Rim.Edge, true, MitredBossRailTrim(wallClock, 1)), new(seam[i], false, joints[i].Later),
            });
            var middle = form.ActiveSurfaceBounds.Midpoint;
            var (point, du, dv) = form.EvaluateWithDerivatives(middle.X, middle.Y);
            var towardBall = arm.Round.Centerline.Start.Midpoint(arm.Round.Centerline.End).OffsetFrom(point);
            var dot = towardBall.Dot(du.Cross(dv));
            if (dot == 0 || !double.IsFinite(dot))
                return false;
            faces[added[i].Index] = new(form, [newLoop], firstSideIsReversed: dot < 0,
                surfaceLabel: new CylinderFaceLabel(arm.Round.Cylinder.Frame, radius));
        }
        loops[site.Root.Index] = new(plateTrims);
        var shells = Shells.ToArray();
        var regions = Regions.ToArray();
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var region = regions[shell.Region.Index];
            if (shell.Vertex.HasValue || !shell.WireEdges.IsEmpty || shell.Faces.Length != Faces.Length)
                return false;
            var sides = Array.ConvertAll(added, id => new BrepFaceUse(id,
                faces[id.Index].FirstSideIsReversed ^ !region.IsExterior));
            shells[i] = new(shell.Region, [.. shell.Faces, .. sides]);
        }
        var radials = new BrepEdgeUseReference[]?[edges.Length];
        var consumed = arms.Select(arm => arm.Rim.Edge).ToHashSet();
        for (var i = 0; i < Edges.Length; i++)
            if (!consumed.Contains(new(i)))
                radials[i] = GetAuthoredRadialUses(i);
        var candidate = new Brep(vertices, edges, loops, faces, shells, regions, radials, tolerance: Tolerance)
            .ReanchorAuthoredRadialUses(token);
        var scale = Math.Max(1, vertices.Max(vertex => vertex.Point.MaximumMagnitude));
        var debit = Math.Min(tolerance / 16, 2 * CertifiedGeometry.Gamma(96) * scale);
        if (!ExactRoundBuilder.TryCoverTaperedWedgeRoundoff(candidate, [.. corners, .. arms.Select(arm => arm.Root)], debit, out var covered))
            return false;
        foreach (var arm in arms)
            covered[arm.Root.Index] = covered[arm.Root.Index] with { Tolerance = Math.Max(covered[arm.Root.Index].Tolerance, GetVertex(arm.Root).Tolerance) };
        candidate = new Brep(covered, edges, loops, faces, shells, regions, radials, tolerance: Tolerance)
            .ReanchorAuthoredRadialUses(token);
        foreach (var id in consumed.Concat(clip.Keys).Concat(rail).Concat(seam))
            if (!candidate.ProvesTwoOwnerTrims(id, tolerance, token))
                return false;
        if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = candidate;
        made = added;
        return true;
    }

    private static MitredBossJoint CreateMitredBossJoint(MitredBossArm arm, Point3d at,
        double earlierWall, double earlierPlate, double laterWall, double laterPlate)
    {
        // The three controls are the two contacts and the old sharp corner.
        // At each height the outward offset is on the bisector between the two walls.
        var w = Math.Sqrt(.5);
        var spatial = BSplineCurve.FromControlNet(2, [arm.WallContact, at, arm.PlateContact], [0, 0, 0, 1, 1, 1], [1, w, 1]);
        return new(spatial, Trim(earlierWall, earlierPlate), Trim(laterWall, laterPlate));

        BSplineCurve Trim(double first, double last)
        {
            var h = (1 + 2 * w) / 3;
            return BSplineCurve.FromControlNet(3,
                [new(first, 1, 0), new(first, 2 * w / (3 * h), 0),
                 new((2 * w * first + last) / (3 * h), 1 / (3 * h), 0), new(last, 0, 0)],
                [0, 0, 0, 0, 1, 1, 1, 1], [1, h, h, 1]);
        }
    }

    private static BSplineCurve MitredBossRailTrim(ParameterInterval clock, double v) =>
        new LineSegment3d(new(clock.Min, v, 0), new(clock.Max, v, 0)).ToBSplineCurve().Reparameterize(clock);

    private bool TryProjectMitredBossTrim(BrepFaceId id, BSplineCurve curve, double tolerance,
        [NotNullWhen(true)] out BSplineCurve? trim)
    {
        trim = null;
        var face = GetFace(id);
        if (face.Plane is not { } plane || !AffineSurfaceChart.TryCreate(face.Surface, out var chart))
            return false;
        var controls = new Point3d[curve.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var uv = chart.ParametersOf(curve.ControlPoints[i]);
            var u = chart.U.Clamp(uv.X);
            var v = chart.V.Clamp(uv.Y);
            if (curve.ControlPoints[i].OffsetFrom(plane.Evaluate(u, v)).Length > tolerance / 16)
                return false;
            controls[i] = new(u, v, 0);
        }
        trim = BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
        return true;
    }

    private bool TryOppositeVertex(BrepEdgeId id, BrepVertexId from, out BrepVertexId to)
    {
        var edge = GetEdge(id);
        var result = edge.StartVertex == from ? edge.EndVertex : edge.EndVertex == from ? edge.StartVertex : null;
        to = result.GetValueOrDefault();
        return result.HasValue && to != from;
    }

    private static bool IsMitredBossStraight(BrepEdge edge) => BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is
        { Degree: 1, Weights.IsEmpty: true, ControlPoints.Length: 2 };

    private bool ProvesTwoOwnerTrims(BrepEdgeId edge, double tolerance, CancellationToken token)
    {
        var interval = GetEdge(edge).Interval;
        if (GetRadialEdgeUses(edge) is not [var a, var b] || a.Face == b.Face)
            return false;
        foreach (var use in GetRadialEdgeUses(edge))
        {
            var trim = GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.Edge != edge || trim.IsReversed != use.IsUpper || trim.ParameterCurve is not { } curve ||
                !interval.HasSameBounds(curve.DomainStart, curve.DomainEnd))
                return false;
        }
        return TryBoundEdgeTrimGap(edge, tolerance, out var gap, token) && gap <= tolerance;
    }
}
