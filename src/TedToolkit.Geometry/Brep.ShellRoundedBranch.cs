// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts open-shell wall continuation in offset/offset_executive/crossing_loops.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellRoundedBranch(BrepFaceId opening, double wall, double tolerance, CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (_faces.Length != 6 || TryReadBossRound(default, tolerance) is not { } fillet)
            return null;

        var roofIndex = Array.FindIndex(_faces, face => face.Loops.Length == 2);
        if (roofIndex < 0)
            return null;
        var roof = new BrepFaceId(roofIndex);
        var roofFace = GetFace(roof);
        var axis = fillet.Roof.Normal;
        if (GetFace(opening).Loops.Length != 1 || ReadRoundPlane(opening, default, tolerance) is not { } lid ||
            !Parallel(lid.Normal, axis) || ReadDisk(roofFace.Loops[0]) is not { } outer ||
            ReadDisk(roofFace.Loops[1]) is not { } foot || Across(foot.Edge, roof) != fillet.Id ||
            ReadDisk(GetFace(opening).Loops[0]) is not { } mouth || Across(mouth.Edge, opening) is not { } bossWall ||
            Across(outer.Edge, roof) is not { } baseWall || bossWall == baseWall ||
            ReadCylinderFarRim(baseWall, outer.Edge) is not { } baseRim || ReadCylinderFarRim(bossWall, mouth.Edge) is not { } bossRim ||
            Across(bossRim, bossWall) != fillet.Id || Across(baseRim, baseWall) is not { } bottom ||
            ReadRoundPlane(bottom, default, tolerance) is not { } sole || !Parallel(sole.Normal, axis.Scale(-1)) ||
            GetFace(bottom).Loops.Length != 1 || ReadDisk(GetFace(bottom).Loops[0]) is not { } floor || floor.Edge != baseRim ||
            ReadCircle(bossRim) is not { } rail || !Parallel(fillet.Torus.Frame.ZAxis, axis, eitherDirection: true))
            return null;

        var root = fillet.Torus;
        var originalBossRadius = root.MajorRadius - root.MinorRadius;
        var baseHeight = outer.Circle.Center.OffsetFrom(floor.Circle.Center).Dot(axis);
        var branchTop = mouth.Circle.Center.OffsetFrom(root.Frame.Origin).Dot(axis);
        var lateral = foot.Circle.Center.OffsetFrom(outer.Circle.Center);
        var centerSpacing = lateral.Length;
        var fit = tolerance / 16;
        if (new[] { outer.Circle, foot.Circle, mouth.Circle, floor.Circle, rail }.Any(circle =>
                !Parallel(circle.Frame.ZAxis, axis, eitherDirection: true)) ||
            !(baseHeight > fit && branchTop > fit && originalBossRadius > fit) ||
            Math.Abs(root.MajorRadius - foot.Circle.Radius) > fit || Math.Abs(rail.Radius - originalBossRadius) > fit ||
            Math.Abs(mouth.Circle.Radius - originalBossRadius) > fit || Math.Abs(floor.Circle.Radius - outer.Circle.Radius) > fit ||
            floor.Circle.Center.Along(axis, baseHeight).OffsetFrom(outer.Circle.Center).Length > fit ||
            foot.Circle.Center.Along(axis, root.MinorRadius).OffsetFrom(root.Frame.Origin).Length > fit ||
            Math.Abs(axis.Dot(lateral)) > fit || root.Frame.Origin.OffsetFrom(rail.Center).Length > fit ||
            root.Frame.Origin.Along(axis, branchTop).OffsetFrom(mouth.Circle.Center).Length > fit ||
            centerSpacing + root.MajorRadius >= outer.Circle.Radius - fit)
            return null;
        foreach (var point in GetFace(fillet.Id).Surface.ControlPoints)
        {
            var height = point.OffsetFrom(foot.Circle.Center).Dot(axis);
            if (height < -fit || height > root.MinorRadius + fit)
                return null;
        }

        var baseRadius = outer.Circle.Radius - wall;
        var branchRadius = originalBossRadius - wall;
        var lower = -baseHeight + 2 * wall;
        if (!(baseRadius > fit && branchRadius > fit && lower < -fit))
            throw new InvalidOperationException("The inward offset consumes the rounded branch or its base.");
        if (centerSpacing + branchRadius >= baseRadius - fit)
            return null;
        var reach = centerSpacing + root.MajorRadius - baseRadius;
        if (Math.Abs(reach) <= fit)
            throw new BrepOffsetWallsTouchException();
        var direction = lateral.TryNormalizeDirection(out var radial) ? radial : outer.Circle.Frame.XAxis;
        if (!Frame3d.TryCreateFromStep(outer.Circle.Center.Along(axis, -wall), axis, direction, out var insetRoof))
            return null;

        var crosses = reach > 0;
        var minor = root.MinorRadius + wall;
        // Use the fitted support relation to make the torus's roof tangency exact in the
        // section chart. Independently rounded world origins can otherwise form tiny extra cuts.
        var roundFrame = Frame3d.Identity.Translate(new(centerSpacing, 0, minor));
        var cavity = BrepPrimitives.BuildRoundedBranchCavity(lower, baseRadius, roundFrame, root.MajorRadius,
            minor, branchTop, crosses, tolerance, cancellationToken).Transform(Transform3d.FromFrame(insetRoof));
        if (!cavity.IsManifoldSolid || cavity.GetMaterialCensus() != (1, 0))
            throw new InvalidOperationException("The displaced round and cylinder do not form one cavity.");

        var generated = crosses ? 2 : 0;
        BrepFaceId[] sourceFaces = [baseWall, bottom, roof, fillet.Id, bossWall, opening];
        var innerCap = new BrepFaceId(cavity._faces.Length - 1);
        for (var i = generated; i < cavity._faces.Length; i++)
            cavity._faces[i] = cavity._faces[i].WithMassAttribute(GetFace(sourceFaces[i - generated]).MassAttribute);
        SupportOffsetLineage? inner = null;
        if (lineage is not null)
        {
            int[][] innerFaces = [.. Enumerable.Range(0, generated).Select(_ => Array.Empty<int>()), .. sourceFaces.Select(face => new[] { face.Index })];
            var sourceEdges = new Dictionary<(int First, int Second), int>();
            for (var i = 0; i < _edges.Length; i++)
            {
                var sides = GetRadialEdgeUses(new(i));
                if (sides.Length != 2 || !sourceEdges.TryAdd(FacePair(sides[0].Face.Index, sides[1].Face.Index), i))
                    return null;
            }
            var innerEdges = new int[cavity._edges.Length][];
            for (var i = 0; i < innerEdges.Length; i++)
            {
                var sides = cavity.GetRadialEdgeUses(new(i));
                var (first, second) = FacePair(sides[0].Face.Index, sides[1].Face.Index);
                if (first < generated && second == generated)
                {
                    // Both side extensions meet the unchanged inset-cylinder roof circle.
                    innerEdges[i] = [outer.Edge.Index];
                    continue;
                }
                var a = innerFaces[first];
                var b = innerFaces[second];
                innerEdges[i] = a.Length == 1 && b.Length == 1 && sourceEdges.TryGetValue(FacePair(a[0], b[0]), out var edge) ? [edge] : [];
            }
            inner = new(innerFaces, innerEdges);
        }
        return AssembleRoundedBranchOpening(opening, cavity, innerCap, tolerance, cancellationToken, inner, lineage);

        (BrepEdgeId Edge, Circle3d Circle)? ReadDisk(BrepLoopId loop)
        {
            var boundary = GetLoop(loop);
            return boundary.TrimCount == 1 && boundary.GetTrim(0).Edge is { } edge && ReadCircle(edge) is { } circle ? (edge, circle) : null;
        }

        Circle3d? ReadCircle(BrepEdgeId id)
        {
            var edge = GetEdge(id);
            if (edge.StartVertex is null || edge.StartVertex != edge.EndVertex)
                return null;
            if (edge.CurveLabel is Circle3d label)
                return label;
            if (edge.Curve is Circle3d circle)
                return circle;
            return edge.Curve is BSplineCurve spline && spline.TryGetAnalyticGeometry(out var geometry, edge.Interval) &&
                geometry is CircularArc3d arc ? arc.Circle : null;
        }

        BrepEdgeId? ReadCylinderFarRim(BrepFaceId id, BrepEdgeId near)
        {
            var face = GetFace(id);
            if (face.Loops.Length != 1 || face.Surface.RecognizeAnalyticSupport(0) is not CylinderSurface3d cylinder ||
                !Parallel(cylinder.Frame.ZAxis, axis, eitherDirection: true))
                return null;
            var loop = GetLoop(face.Loops[0]);
            if (loop.TrimCount != 4 || loop.Edges.Length != 4)
                return null;
            var uses = loop.Edges.ToArray().GroupBy(use => use.Edge).ToDictionary(group => group.Key, group => group.Count());
            if (uses.Count != 3 || uses.GetValueOrDefault(near) != 1)
                return null;
            var seam = uses.Single(entry => entry.Value == 2).Key;
            if (!IsAffineBooleanEdge(GetEdge(seam).Curve))
                return null;
            var far = uses.Single(entry => entry.Key != near && entry.Value == 1).Key;
            return Matches(ReadCircle(near)) && Matches(ReadCircle(far)) ? far : null;

            bool Matches(Circle3d? circle) => circle is { } rim && Math.Abs(rim.Radius - cylinder.Radius) <= tolerance / 16 &&
                rim.Center.OffsetFrom(cylinder.Frame.Origin).Cross(axis).Length <= tolerance / 16;
        }

        BrepFaceId? Across(BrepEdgeId edge, BrepFaceId face)
        {
            var uses = GetRadialEdgeUses(edge);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face)
                return null;
            return uses[0].Face == face ? uses[1].Face : uses[1].Face == face ? uses[0].Face : null;
        }

        static bool Parallel(Vector3d a, Vector3d b, bool eitherDirection = false) =>
            a.Cross(b).Length <= 1e-12 && (eitherDirection || a.Dot(b) > 0);

        static (int, int) FacePair(int a, int b) => (Math.Min(a, b), Math.Max(a, b));
    }

    private Brep AssembleRoundedBranchOpening(BrepFaceId opening, Brep cavity, BrepFaceId innerCap, double tolerance,
        CancellationToken cancellationToken, SupportOffsetLineage? inner, ShellLineage? lineage)
    {
        var pair = BrepStitcher.Compose([this, cavity]);
        var outerCap = GetFace(opening);
        var capPlane = ReadAxialCapPlane(outerCap, tolerance, allowCapRoundoff: true)!;
        var originalUse = ReadOutwardFaceUse(opening);
        var innerUse = cavity.ReadOutwardFaceUse(innerCap);
        var innerIndex = _faces.Length + innerCap.Index;
        var innerRim = pair.GetLoop(pair._faces[innerIndex].Loops[0]).GetTrim(0);
        var edge = innerRim.Edge!.Value;
        var uv = pair.ProjectControlBoundary(pair.GetEdge(edge), capPlane, outerCap.Surface.ActiveSurfaceBounds, edge);
        var reverse = innerUse.IsReversed == originalUse.IsReversed;
        var hole = new BrepLoop([innerRim with { ParameterCurve = uv, IsReversed = innerRim.IsReversed != reverse }]);
        var cap = new BrepFace(capPlane, outerCap.Surface.ActiveSurfaceBounds, [outerCap.Loops[0], new(pair._loops.Length)],
            originalUse.IsReversed, outerCap.MassAttribute).WithTolerance(outerCap.Tolerance);
        var take = Enumerable.Repeat(true, pair._faces.Length).ToArray();
        take[opening.Index] = false;
        take[innerIndex] = false;
        var outside = Enumerable.Range(0, _faces.Length).Where(i => take[i]).Select(i => ReadOutwardFaceUse(new(i))).ToList();
        for (var i = 0; i < cavity._faces.Length; i++)
            if (i != innerCap.Index)
                outside.Add(new(new(_faces.Length + i), !cavity.ReadOutwardFaceUse(new(i)).IsReversed));
        outside.Add(new(new(pair._faces.Length), originalUse.IsReversed));
        var boundary = new Brep(pair._vertices, pair._edges, [.. pair._loops, hole], [.. pair._faces, cap],
            [new(new(0), [.. outside])], [new(true, [new(0)])], tolerance);
        var compacted = BrepStitcher.KeepFaces(boundary, [.. take, true], out var edgeMap, out _, keepWires: false);
        var shell = BrepStitcher.AssembleSelectedBoundary(compacted, cancellationToken);
        lineage?.ReadRebuiltOpenings(this, cavity, inner!, take, [opening.Index], edgeMap, shell._edges.Length);
        return shell.UpdateTolerances(cancellationToken).Body;
    }
}
