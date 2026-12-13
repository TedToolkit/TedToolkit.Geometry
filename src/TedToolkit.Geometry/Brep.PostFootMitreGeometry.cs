// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Prepares the original three-sector post mitre in blend.rs::post_foot_blends_keep_the_mitre_without_a_through_cut.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal sealed record PostFootMitreEnd(BrepEdgeId Guide, BrepFaceId Wall, PostFootFarCap Far, BSplineSurface Surface,
        CylinderFaceLabel? Cylinder, PlanarSurface3d? Facet, BSplineCurve SeamParameters, double WallStart);

    internal sealed record PostFootMitreGeometry(BrepVertexId Corner, BrepEdgeId Upright, double UprightStation, BrepFaceId Floor,
        BSplineCurve Seam, PostFootMitreEnd First, PostFootMitreEnd Second);

    internal bool TryPreparePostFootMitre(BrepEdgeRound first, BrepEdgeRound second, BrepBlendRunOutKind kind,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out PostFootMitreGeometry? geometry)
    {
        geometry = null;
        token.ThrowIfCancellationRequested();
        var size = first.Radius;
        if (!(tolerance > 0 && double.IsFinite(tolerance) && size > tolerance && double.IsFinite(size)) ||
            size != second.Radius || first.Edge == second.Edge ||
            kind is not (BrepBlendRunOutKind.Round or BrepBlendRunOutKind.Chamfer) ||
            (uint)first.Edge.Index >= (uint)_edges.Length || (uint)second.Edge.Index >= (uint)_edges.Length ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var edgeA = GetEdge(first.Edge);
            var edgeB = GetEdge(second.Edge);
            if (edgeA is not { StartVertex: { } a0, EndVertex: { } a1 } ||
                edgeB is not { StartVertex: { } b0, EndVertex: { } b1 } ||
                new[] { a0, a1 }.Intersect([b0, b1]).ToArray() is not [var corner] ||
                !TryReadPostFootRay(first.Edge, corner, tolerance, token, out var a) ||
                !TryReadPostFootRay(second.Edge, corner, tolerance, token, out var b))
                return false;
            var all = ReadMitreIncidences(corner, token);
            if (all.Length != 3 ||
                all.Where(id => id != a.Id && id != b.Id).ToArray() is not [var upright] ||
                !TryReadPostFootRay(upright, corner, tolerance, token, out var up))
                return false;
            if (!TryReadPostFootCardinal(a.Direction, out var axisA) || !TryReadPostFootCardinal(b.Direction, out var axisB) ||
                !TryReadPostFootCardinal(up.Direction, out var axisH) ||
                axisA.Component == axisB.Component || axisA.Component == axisH.Component || axisB.Component == axisH.Component ||
                GetEdgeConvexityAtVertex(a.Id, corner, 1e-8) is not false ||
                GetEdgeConvexityAtVertex(b.Id, corner, 1e-8) is not false ||
                GetEdgeConvexityAtVertex(up.Id, corner, 1e-8) is not true)
                return false;

            var room = size + 8 * Math.Max(Tolerance, tolerance);
            var at = GetVertex(corner).Point;
            var jointFloor = at.Along(a.Direction, -size).Along(b.Direction, -size);
            var jointWall = at.Along(up.Direction, size);
            if (!(a.Length > room && b.Length > room && up.Length > room) ||
                !TryReadAdjacentMitreOwner(a.Id, b.Id, corner, out var floor) ||
                !TryReadAdjacentMitreOwner(a.Id, up.Id, corner, out var wallA) ||
                !TryReadAdjacentMitreOwner(b.Id, up.Id, corner, out var wallB) ||
                floor == wallA || floor == wallB || wallA == wallB ||
                !TryReadPostFootMitrePlane(floor, up.Direction, at, out var floorPlane) ||
                !TryReadMitreStation(up.Id, jointWall, tolerance, out var uprightStation) ||
                !ReadArm(a, b.Direction.Scale(-1), wallA, out var endA, out var seamA) ||
                !ReadArm(b, a.Direction.Scale(-1), wallB, out var endB, out var seamB) ||
                endA.Far.Face == endB.Far.Face || !seamA.ControlPoints.SequenceEqual(seamB.ControlPoints) ||
                !seamA.Weights.SequenceEqual(seamB.Weights))
                return false;
            geometry = new(corner, up.Id, uprightStation, floor, seamA, endA, endB);
            return true;

            bool ReadArm(PostFootRay ray, Vector3d outward, BrepFaceId wall,
                [NotNullWhen(true)] out PostFootMitreEnd? arm, [NotNullWhen(true)] out BSplineCurve? seam)
            {
                arm = null;
                seam = null;
                var finish = GetVertex(ray.End).Point;
                if (!TryReadPostFootMitrePlane(wall, outward, at, out var wallPlane) ||
                    !ExactRoundBuilder.TryCreateStraightRound(
                        new(floorPlane, Math.CopySign(size, floorPlane.Normal.Dot(up.Direction))),
                        new(wallPlane, Math.CopySign(size, wallPlane.Normal.Dot(outward))),
                        at.Along(ray.Direction, -size), finish, out var patch, tolerance) ||
                    patch.FirstRail.Start != jointFloor || patch.SecondRail.Start.Along(ray.Direction, size) != jointWall)
                    return false;

                var surface = patch.Surface;
                var window = surface.ActiveSurfaceBounds;
                var wallStart = size;
                CylinderFaceLabel? cylinder = null;
                PlanarSurface3d? facet = null;
                BSplineCurve parameters;
                if (kind == BrepBlendRunOutKind.Round)
                {
                    if (!TryReadPostFootRoundMitre(surface, at, outward, ray.Direction, size, jointFloor, jointWall,
                            out seam, out var roundParameters))
                        return false;
                    parameters = roundParameters;
                    cylinder = new(patch.Cylinder.Frame, size);
                }
                else
                {
                    facet = PlanarSurface3d.FromPoints(jointFloor, patch.FirstRail.End, patch.SecondRail.Start);
                    window = new(0, 0, 1, 1);
                    surface = facet.CreatePatch(window);
                    seam = new LineSegment3d(jointFloor, jointWall).ToBSplineCurve();
                    var uv = facet.GetParameters(jointWall);
                    if (uv.Y != 1 || !(0 < uv.X && uv.X < 1))
                        return false;
                    parameters = new LineSegment3d(default, new(uv.X, uv.Y, 0)).ToBSplineCurve();
                    wallStart = uv.X;
                }

                if (!(window.U.Min < wallStart && wallStart < window.U.Max) ||
                    !seam.TryBoundLiftGap(parameters, surface, out var gap, resolution: tolerance / 16, sufficientBound: tolerance,
                        cancellationToken: token) || gap > tolerance ||
                    !TryReadPostFootMitreFarCap(ray, floor, wall, patch, surface, tolerance, token, out var far))
                    return false;
                arm = new(ray.Id, wall, far, surface, cylinder, facet, parameters, wallStart);
                return true;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or
                                      KeyNotFoundException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadPostFootRoundMitre(BSplineSurface surface, Point3d at, Vector3d outward, Vector3d along, double size,
        Point3d jointFloor, Point3d jointWall, [NotNullWhen(true)] out BSplineCurve? seam,
        [NotNullWhen(true)] out BSplineCurve? parameters)
    {
        seam = null;
        parameters = null;
        var window = surface.ActiveSurfaceBounds;
        if (window.U.Min != 0 || window.V != new ParameterInterval(0, 1))
            return false;
        var profile = surface.CreateIsoCurveAtU(window.U.Min);
        if (profile is not { Degree: 2, ControlPoints.Length: 3, Weights.Length: 3 })
            return false;
        Span<Point3d> spatial = stackalloc Point3d[3];
        Span<double> axial = stackalloc double[3];
        for (var i = 0; i < spatial.Length; i++)
        {
            var point = profile.ControlPoints[i];
            var shift = size - point.OffsetFrom(at).Dot(outward);
            if (!(0 <= shift && shift <= size))
                return false;
            spatial[i] = point.Along(along, shift);
            axial[i] = shift * profile.Weights[i];
        }
        if (spatial[0] != jointFloor || spatial[^1] != jointWall)
            return false;

        // The axial coordinate follows the same rational meridian as the section.
        // Multiplying its quadratic denominator by the section's linear clock
        // gives the homogeneous cubic ordinate for the trim on each cylinder.
        ReadOnlySpan<double> weight = profile.Weights;
        Span<double> cubicW = stackalloc double[4];
        Span<double> cubicU = stackalloc double[4];
        Elevate(weight, cubicW);
        Elevate(axial, cubicU);
        ReadOnlySpan<double> cubicV = [0, weight[0] / 3, 2 * weight[1] / 3, weight[2]];
        Span<Point3d> uv = stackalloc Point3d[4];
        for (var i = 0; i < uv.Length; i++)
        {
            var p = new Point2d(cubicU[i] / cubicW[i], cubicV[i] / cubicW[i]);
            if (!window.Contains(p))
                return false;
            uv[i] = new(p.X, p.Y, 0);
        }
        seam = BSplineCurve.FromControlNet(2, spatial, profile.Knots, weight);
        parameters = BSplineCurve.FromControlNet(3, uv, [0, 0, 0, 0, 1, 1, 1, 1], cubicW);
        return true;

        static void Elevate(ReadOnlySpan<double> quadratic, Span<double> cubic)
        {
            cubic[0] = quadratic[0];
            cubic[1] = (quadratic[0] + 2 * quadratic[1]) / 3;
            cubic[2] = (2 * quadratic[1] + quadratic[2]) / 3;
            cubic[3] = quadratic[2];
        }
    }

    private bool TryReadPostFootMitreFarCap(PostFootRay ray, BrepFaceId floor, BrepFaceId wall, StraightRoundPatch patch,
        BSplineSurface surface, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out PostFootFarCap? far)
    {
        far = null;
        var at = GetVertex(ray.End).Point;
        var incident = ReadMitreIncidences(ray.End, token);
        if (incident.Length != 3 ||
            !FindStop(floor, out var floorStop, out var cap) || !FindStop(wall, out var wallStop, out var other) ||
            cap != other || floorStop == wallStop ||
            !TryReadAdjacentMitreOwner(floorStop, wallStop, ray.End, out var capOwner) || capOwner != cap ||
            !TryReadPostFootMitrePlane(cap, ray.Direction, at, out var plane) ||
            GetFace(cap).ModeledDomain is not { } domain ||
            !TryReadMitreStation(floorStop, patch.FirstRail.End, tolerance, out var floorStation) ||
            !TryReadMitreStation(wallStop, patch.SecondRail.End, tolerance, out var wallStation))
            return false;

        var rib = surface.CreateIsoCurveAtU(surface.ActiveSurfaceBounds.U.Max);
        var controls = new Point3d[rib.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var p = plane.GetParameters(rib.ControlPoints[i]);
            if (!domain.Contains(p))
                return false;
            controls[i] = new(p.X, p.Y, 0);
        }
        var parameters = BSplineCurve.FromControlNet(rib.Degree, controls, rib.Knots, rib.Weights);
        if (!rib.TryBoundLiftGap(parameters, plane.CreatePatch(domain), out var gap,
                resolution: tolerance / 16, sufficientBound: tolerance, cancellationToken: token) || gap > tolerance)
            return false;
        far = new(cap, floorStop, floorStation, wallStop, wallStation, parameters, domain);
        return true;

        bool FindStop(BrepFaceId owner, out BrepEdgeId stop, out BrepFaceId otherFace)
        {
            stop = default;
            otherFace = default;
            if (incident.Where(id => id != ray.Id && GetFaceEdgeIds(owner).Contains(id)).ToArray() is not [var candidate] ||
                !TryReadPostFootRay(candidate, ray.End, tolerance, token, out _) ||
                !TryReadAdjacentMitreOwner(ray.Id, candidate, ray.End, out var side) || side != owner ||
                GetRadialEdgeUses(candidate) is not [var a, var b] || (a.Face == owner) == (b.Face == owner))
                return false;
            stop = candidate;
            otherFace = a.Face == owner ? b.Face : a.Face;
            return true;
        }
    }

    private BrepEdgeId[] ReadMitreIncidences(BrepVertexId vertex, CancellationToken token)
    {
        var result = new List<BrepEdgeId>(3);
        for (var i = 0; i < _edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (_edges[i].StartVertex == vertex || _edges[i].EndVertex == vertex)
                result.Add(new(i));
        }
        return result.ToArray();
    }

    private bool TryReadAdjacentMitreOwner(BrepEdgeId first, BrepEdgeId second, BrepVertexId vertex, out BrepFaceId owner)
    {
        owner = default;
        if (GetRadialEdgeUses(first) is not [var a, var b] ||
            GetRadialEdgeUses(second) is not [var x, var y] ||
            a.Face == b.Face || x.Face == y.Face)
            return false;
        if ((a.Face == x.Face || a.Face == y.Face) == (b.Face == x.Face || b.Face == y.Face))
            return false;
        var left = a.Face == x.Face || a.Face == y.Face ? a : b;
        var right = left.Face == x.Face ? x : y;
        if (left.LoopIndex != right.LoopIndex)
            return false;
        var loop = GetLoop(GetFace(left.Face).Loops[left.LoopIndex]);
        var firstTrim = loop.GetTrim(left.TrimIndex);
        var secondTrim = loop.GetTrim(right.TrimIndex);
        if (firstTrim.Edge != first || secondTrim.Edge != second || firstTrim.ParameterCurve is null || secondTrim.ParameterCurve is null)
            return false;
        var firstStarts = ReadEndpoint(first, firstTrim.IsReversed) == vertex;
        var secondStarts = ReadEndpoint(second, secondTrim.IsReversed) == vertex;
        if (firstStarts == secondStarts ||
            (firstStarts ? right.TrimIndex + 1 : left.TrimIndex + 1) % loop.TrimCount !=
                (firstStarts ? left.TrimIndex : right.TrimIndex))
            return false;
        owner = left.Face;
        return true;
    }

    private bool TryReadPostFootMitrePlane(BrepFaceId owner, Vector3d outward, Point3d point,
        [NotNullWhen(true)] out PlanarSurface3d? plane)
    {
        plane = null;
        if (GetFace(owner) is not { Plane: { } original, ModeledDomain: not null, SurfaceLabel: null,
                ProceduralBlend: null, ProceduralSweep: null, ScrewSweepDefinition: null, DraftedSurface: null, NativeScrewProvenance: null } ||
            !TryReadPostFootCardinal(outward, out var axis) ||
            !LiesOnPostFootLevel(original, axis, axis.Read(point)) ||
            (ReadOutwardFaceUse(owner).IsReversed ? original.Normal.Scale(-1) : original.Normal) != outward)
            return false;
        plane = original;
        return true;
    }

    private bool TryReadMitreStation(BrepEdgeId source, Point3d point, double tolerance, out double station)
    {
        station = default;
        var interval = GetEdge(source).Interval;
        if (ClosestPointOnEdge(source, point, 0) is not { Distance: var gap, EdgeParameter: { } t } ||
            !(gap <= tolerance / 8 && interval.Min < t && t < interval.Max))
            return false;
        station = t;
        return true;
    }
}
