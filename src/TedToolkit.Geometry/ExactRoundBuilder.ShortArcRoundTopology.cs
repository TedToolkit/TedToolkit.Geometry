// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Closes the five top rounds of the short-arc SolidCore case #17511.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record ShortArcTopologyPatch(BSplineSurface Surface, IBrepFaceLabel Label);
    private sealed record ShortArcTopologyJoint(BSplineCurve Spatial, BSplineCurve Earlier, BSplineCurve Later);

    internal static bool TryRoundShortArcTopPerimeter(Brep body, ReadOnlySpan<BrepEdgeRound> selection, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId[] made, bool reportInSelectionOrder = false)
    {
        result = null;
        made = [];
        if (!TryPrepareShortArcRoundCrossing(body, selection, tolerance, token, out var geometry))
            return false;
        try
        {
            if (!TryAssembleShortArcTopPerimeter(body, geometry, tolerance, token, out var rounded, out var built))
                return false;
            if (reportInSelectionOrder)
            {
                var ordered = new BrepFaceId[selection.Length];
                for (var i = 0; i < selection.Length; i++)
                {
                    var guide = selection[i].Edge;
                    var arm = Array.FindIndex(geometry.Arms, item => item.Guide == guide);
                    if (arm < 0)
                        return false;
                    ordered[i] = built[arm];
                }
                built = ordered;
            }
            result = rounded;
            made = built;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryAssembleShortArcTopPerimeter(Brep source, ShortArcRoundCrossing geometry, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId[] made)
    {
        result = null;
        made = [];
        var topology = new ShortArcTopologyPatch[5];
        topology[0] = new(geometry.Arc.Surface, geometry.Arc.SurfaceLabel);
        for (var i = 1; i < topology.Length; i++)
        {
            if (geometry.Arms[i].Straight is not { } patch)
                return false;
            topology[i] = new(patch.Surface, new CylinderFaceLabel(patch.Cylinder.Frame, patch.Cylinder.Radius));
        }

        var joints = new ShortArcTopologyJoint[5];
        var tangent = topology[0].Surface.CreateIsoCurveAtU(0).Reverse();
        var lastU = topology[4].Surface.ActiveSurfaceBounds.U.Max;
        joints[0] = new(tangent, ShortArcLineTrim(lastU, 1, lastU, 0, new(0, 1)),
            ShortArcLineTrim(0, 1, 0, 0, new(0, 1)));
        var crossing = geometry.EvaluateCrossings(Math.PI / 2).OnArc;
        if (!TryFitShortArcRoundRib(geometry, crossing, reverse: false, tolerance, token, out var fitted))
            return false;
        joints[1] = new(fitted.Spatial, fitted.TorusParameters, fitted.CylinderParameters);

        var vertices = new BrepVertex[source.Vertices.Length + 5];
        var edges = new BrepEdge[source.Edges.Length + 10];
        var loops = new BrepLoop[source.Loops.Length + 5];
        var faces = new BrepFace[source.Faces.Length + 5];
        source.Vertices.CopyTo(vertices);
        source.Edges.CopyTo(edges);
        source.Loops.CopyTo(loops);
        source.Faces.CopyTo(faces);
        var lower = geometry.Arms.Select(arm => arm.OriginalCorner).ToArray();
        var upper = Enumerable.Range(source.Vertices.Length, 5).Select(index => new BrepVertexId(index)).ToArray();
        var ribs = Enumerable.Range(source.Edges.Length, 5).Select(index => new BrepEdgeId(index)).ToArray();
        var top = Enumerable.Range(source.Edges.Length + 5, 5).Select(index => new BrepEdgeId(index)).ToArray();
        var faceIds = Enumerable.Range(source.Faces.Length, 5).Select(index => new BrepFaceId(index)).ToArray();
        var held = new Dictionary<BrepEdgeId, ParameterInterval>();
        var originals = new Dictionary<BrepEdgeId, int>();
        var capTrims = new BSplineCurve[5];
        var wallTrims = new BSplineCurve[5];
        var lowerTrims = new BSplineCurve[5];
        var upperTrims = new BSplineCurve[5];

        for (var i = 0; i < geometry.Arms.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var arm = geometry.Arms[i];
            var upright = source.GetEdge(arm.Upright);
            var guide = source.GetEdge(arm.Guide);
            if (source.GetVertex(lower[i]).MassAttribute.HasValue || guide.MassAttribute.HasValue ||
                guide.IsNativeBareLine is not null || upright.StartVertex != lower[i] && upright.EndVertex != lower[i])
                return false;
            var atStart = upright.StartVertex == lower[i];
            var fraction = geometry.Radius / geometry.GuideHeight;
            var cut = upright.Interval.Evaluate(atStart ? fraction : 1 - fraction);
            if (!(upright.Interval.Min < cut && cut < upright.Interval.Max))
                return false;
            var interval = atStart ? new ParameterInterval(cut, upright.Interval.Max) : new(upright.Interval.Min, cut);
            vertices[lower[i].Index] = source.GetVertex(lower[i]) with { Point = upright.Curve.Evaluate(cut) };
            edges[arm.Upright.Index] = (upright with { Interval = interval })
                .WithNativeCarrier(upright.IsNativeBareLine, upright.NativeLineBasis);
            held.Add(arm.Upright, interval);
            originals.Add(arm.Guide, i);
        }

        for (var i = 2; i < topology.Length; i++)
        {
            var earlier = i - 1;
            var foot = vertices[lower[i].Index].Point;
            var cut = ReadShortArcSectionCorner(geometry, i);
            if (!TryCreateShortArcLineMitre(geometry, earlier, i, foot, cut, tolerance, token, out var joint))
                return false;
            joints[i] = joint;
        }

        for (var i = 0; i < topology.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var next = (i + 1) % topology.Length;
            var form = topology[i].Surface;
            var active = form.ActiveSurfaceBounds;
            var joint = joints[i];
            vertices[upper[i].Index] = new(joint.Spatial.Evaluate(1));
            edges[ribs[i].Index] = new(joint.Spatial, new(0, 1), lower[i], upper[i]);
            var firstU = joint.Later.Evaluate(1).X;
            var last = joints[next].Earlier.Evaluate(1).X;
            if (!(firstU < last) || !active.U.Contains(firstU) || !active.U.Contains(last))
                return false;
            var capInterval = new ParameterInterval(firstU, last);
            var capRail = form.CreateIsoCurveAtV(0, capInterval);
            var wallRail = form.CreateIsoCurveAtV(1);
            var guide = geometry.Arms[i].Guide;
            edges[guide.Index] = new(wallRail, active.U, lower[i], lower[next])
            {
                CurveLabel = i == 0 ? (ICurve3d)geometry.Arc.SecondRail.Circle : null,
                Tolerance = source.GetEdge(guide).Tolerance,
                RayTraversalIsReversed = source.GetEdge(guide).RayTraversalIsReversed ^ (source.GetEdge(guide).StartVertex != lower[i]),
            };
            edges[top[i].Index] = new(capRail, capInterval, upper[i], upper[next])
            {
                CurveLabel = i == 0 ? (ICurve3d)geometry.Arc.FirstRail.Circle : null,
            };
            if (!TryProjectShortArcRail(source.GetFace(geometry.Cap), capRail, out var capTrim) ||
                !(i == 0 ? TryReadShortArcWallClock(source, geometry, active.U, out var wallTrim) :
                    TryProjectShortArcRail(source.GetFace(geometry.Arms[i].Wall), wallRail, out wallTrim)) || wallTrim is null)
                return false;
            capTrims[i] = capTrim;
            wallTrims[i] = wallTrim;
            lowerTrims[i] = ShortArcLineTrim(active.U.Min, 1, active.U.Max, 1, active.U);
            upperTrims[i] = ShortArcLineTrim(firstU, 0, last, 0, capInterval);
        }

        if (!Rewrite(geometry.Cap, isCap: true))
            return false;
        foreach (var arm in geometry.Arms)
        {
            if (!Rewrite(arm.Wall, isCap: false))
                return false;
        }
        for (var i = 0; i < topology.Length; i++)
        {
            var next = (i + 1) % topology.Length;
            var loop = new BrepLoopId(source.Loops.Length + i);
            loops[loop.Index] = new BrepLoop(new BrepEdgeUse[]
            {
                new(top[i], false, upperTrims[i]), new(ribs[next], true, joints[next].Earlier),
                new(geometry.Arms[i].Guide, true, lowerTrims[i]), new(ribs[i], false, joints[i].Later),
            });
            faces[faceIds[i].Index] = new(topology[i].Surface, [loop], firstSideIsReversed: true, surfaceLabel: topology[i].Label);
        }

        var regions = source.Regions.ToArray();
        var shells = source.Shells.ToArray();
        if (shells.Length != 2 || regions.Where(region => region.IsExterior).ToArray() is not [var exterior] ||
            regions.Where(region => !region.IsVoid).ToArray() is not [var interior] ||
            exterior.Shells is not [var outside] || interior.Shells is not [var inside] || outside == inside)
            return false;
        foreach (var id in new[] { outside, inside })
        {
            var old = shells[id.Index];
            if (old.Faces.Length != source.Faces.Length || old.Vertex.HasValue || !old.WireEdges.IsEmpty)
                return false;
            shells[id.Index] = new(old.Region, [.. old.Faces, .. faceIds.Select(face => new BrepFaceUse(face, id == outside))]);
        }

        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < source.Edges.Length; i++)
        {
            if (!originals.ContainsKey(new(i)))
                radial[i] = source.GetAuthoredRadialUses(i);
        }

        var candidate = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: source.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        var cover = Math.Min(tolerance / 16, 2 * geometry.SourceDebit);
        if (!TryCoverTaperedWedgeRoundoff(candidate, [.. lower, .. upper], cover, out var covered))
            return false;
        foreach (var id in lower)
            covered[id.Index] = covered[id.Index] with { Tolerance = Math.Max(covered[id.Index].Tolerance, source.GetVertex(id).Tolerance) };
        candidate = new Brep(covered, edges, loops, faces, shells, regions, radial, tolerance: source.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        for (var i = 0; i < candidate.Edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            if (id == ribs[1])
            {
                // The exact fitted clock already has a whole proof on both owners.
                // Keep its spatial curve and both parameter curves without a refit.
                if (candidate.GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face ||
                    !HeldRib(a) || !HeldRib(b))
                    return false;
                continue;
            }
            if (!HasCertifiedTwoOwnerTrims(candidate, id, tolerance, requireSameClock: true, token))
                return false;
        }
        if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = candidate;
        made = faceIds;
        return true;

        bool HeldRib(BrepEdgeUseReference use)
        {
            var expected = use.Face == faceIds[0] ? fitted.TorusParameters :
                use.Face == faceIds[1] ? fitted.CylinderParameters : null;
            var trim = candidate.GetLoop(candidate.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            return expected is not null && ReferenceEquals(trim.ParameterCurve, expected) &&
                trim.Edge == ribs[1] && trim.IsReversed == use.IsUpper;
        }

        bool Rewrite(BrepFaceId face, bool isCap)
        {
            var loop = source.GetFace(face).Loops[0];
            var input = source.GetLoop(loop);
            var trims = new BrepTrim[input.TrimCount];
            for (var j = 0; j < trims.Length; j++)
            {
                var trim = input.GetTrim(j);
                if (trim.Edge is not { } id)
                    return false;
                if (originals.TryGetValue(id, out var i))
                {
                    var old = source.GetEdge(id);
                    trims[j] = trim with
                    {
                        Edge = isCap ? top[i] : id,
                        IsReversed = trim.IsReversed ^ (old.StartVertex != lower[i]),
                        ParameterCurve = isCap ? capTrims[i] : wallTrims[i],
                    };
                }
                else if (held.TryGetValue(id, out var clock))
                {
                    var authored = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
                    trims[j] = trim with { ParameterCurve = new BoundedUvCurve(authored, clock) };
                }
                else
                {
                    trims[j] = trim;
                }
            }
            loops[loop.Index] = new(trims);
            return true;
        }
    }

    private static Point3d ReadShortArcSectionCorner(ShortArcRoundCrossing geometry, int corner)
    {
        var q = geometry.Radius;
        var left = q - geometry.DiagonalRun;
        var bottom = q - geometry.BottomDepth;
        var right = geometry.GuideRadius - q;
        var diagonal = double.Hypot(geometry.DiagonalRun, geometry.DiagonalFall);
        var leftTop = geometry.GuideRadius - geometry.DiagonalFall +
            q * (geometry.DiagonalFall - diagonal) / geometry.DiagonalRun;
        return geometry.TopFrame.ToWorld(corner switch
        {
            2 => new Point3d(left, leftTop, 0),
            3 => new Point3d(left, bottom, 0),
            4 => new Point3d(right, bottom, 0),
            _ => throw new ArgumentOutOfRangeException(nameof(corner)),
        });
    }

    private static bool TryCreateShortArcLineMitre(ShortArcRoundCrossing geometry, int earlier, int later, Point3d foot,
        Point3d cut, double tolerance, CancellationToken token, [NotNullWhen(true)] out ShortArcTopologyJoint? joint)
    {
        joint = null;
        if (geometry.Arms[earlier].Straight is not { } first || geometry.Arms[later].Straight is not { } second)
            return false;
        var axis = geometry.TopFrame.ZAxis;
        var rise = axis.Scale(geometry.Radius);
        var move = cut.OffsetFrom(foot).Subtract(rise);
        var quarter = new CircularArc3d(new(Frame3d.Identity, 1), 0, Math.PI / 2).ToBSplineCurve();
        var middle = quarter.ControlPoints[1];
        var spatial = BSplineCurve.FromControlNet(2, [foot, foot.Along(move, 1 - middle.X).Along(rise, middle.Y), cut],
            quarter.Knots, quarter.Weights);
        if (!Parameters(first, first.Surface.ActiveSurfaceBounds.U.Max, out var a) ||
            !Parameters(second, second.Surface.ActiveSurfaceBounds.U.Min, out var b))
            return false;
        joint = new(spatial, a, b);
        return true;

        bool Parameters(StraightRoundPatch patch, double baseStation, [NotNullWhen(true)] out BSplineCurve? trim)
        {
            trim = null;
            if (!patch.Centerline.End.OffsetFrom(patch.Centerline.Start).TryNormalizeDirection(out var along))
                return false;
            var station = cut.OffsetFrom(patch.FirstRail.Start).Dot(along);
            var bounds = patch.Surface.ActiveSurfaceBounds.U;
            if (!bounds.Contains(station))
                return false;
            var w = quarter.Weights[1];
            var elevated = (1 + 2 * w) / 3;
            // Elevate the quadratic rational U data and multiply its denominator by
            // the affine V clock. Both charts then follow the same rational meridian.
            trim = BSplineCurve.FromControlNet(3,
                [new(baseStation, 1, 0), new(baseStation, 2 * w / (3 * elevated), 0),
                 new((2 * w * baseStation + station) / (3 * elevated), 1 / (3 * elevated), 0), new(station, 0, 0)],
                [0, 0, 0, 0, 1, 1, 1, 1], [1, elevated, elevated, 1]);
            return spatial.TryBoundLiftGap(trim, patch.Surface, out var gap, resolution: tolerance / 16,
                sufficientBound: tolerance / 2, cancellationToken: token) && gap <= tolerance / 2;
        }
    }

    private static BSplineCurve ShortArcLineTrim(double a, double b, double c, double d, ParameterInterval clock) =>
        new LineSegment3d(new(a, b, 0), new(c, d, 0)).ToBSplineCurve().Reparameterize(clock);

    private static bool TryProjectShortArcRail(BrepFace owner, BSplineCurve rail, [NotNullWhen(true)] out BSplineCurve? parameters)
    {
        parameters = null;
        if ((owner.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(owner.Surface, relativeTolerance: 0)) is not { } plane)
            return false;
        var controls = new Point3d[rail.ControlPoints.Length];
        var bounds = owner.Surface.ActiveSurfaceBounds;
        for (var i = 0; i < controls.Length; i++)
        {
            var raw = plane.GetParameters(rail.ControlPoints[i]);
            if (raw.X < bounds.U.Min - OpenChartRoundoff(bounds.U) || raw.X > bounds.U.Max + OpenChartRoundoff(bounds.U) ||
                raw.Y < bounds.V.Min - OpenChartRoundoff(bounds.V) || raw.Y > bounds.V.Max + OpenChartRoundoff(bounds.V))
                return false;
            var uv = new Point2d(bounds.U.Clamp(raw.X), bounds.V.Clamp(raw.Y));
            controls[i] = new(uv.X, uv.Y, 0);
        }
        parameters = BSplineCurve.FromControlNet(rail.Degree, controls, rail.Knots, rail.Weights);
        return true;
    }

    private static bool TryReadShortArcWallClock(Brep source, ShortArcRoundCrossing geometry, ParameterInterval clock,
        [NotNullWhen(true)] out BSplineCurve? trim)
    {
        trim = null;
        var arm = geometry.Arms[0];
        var face = source.GetFace(arm.Wall);
        if (!Read(arm.Guide, out var from, out var to) || !Read(arm.Bottom, out var below, out var other))
            return false;
        // The pinned exchange stores the conic in U. An ordinary linear sweep
        // keeps the profile in V, so read the two actual original iso clocks.
        var angularU = from.Y == to.Y;
        if (Axial(from) != Axial(to) || Axial(below) != Axial(other) || Angular(from) == Angular(to) ||
            Math.Min(Angular(from), Angular(to)) != Math.Min(Angular(below), Angular(other)) ||
            Math.Max(Angular(from), Angular(to)) != Math.Max(Angular(below), Angular(other)))
            return false;
        var coordinate = Axial(from) + (Axial(below) - Axial(from)) * (geometry.Radius / geometry.GuideHeight);
        if (source.GetEdge(arm.Guide).StartVertex != arm.OriginalCorner)
            (from, to) = (to, from);
        trim = angularU ? ShortArcLineTrim(from.X, coordinate, to.X, coordinate, clock) :
            ShortArcLineTrim(coordinate, from.Y, coordinate, to.Y, clock);
        return true;

        double Angular(Point3d uv) => angularU ? uv.X : uv.Y;
        double Axial(Point3d uv) => angularU ? uv.Y : uv.X;

        bool Read(BrepEdgeId id, out Point3d first, out Point3d last)
        {
            first = last = default;
            if (source.GetRadialEdgeUses(id).ToArray().Where(use => use.Face == arm.Wall).ToArray() is not [var use])
                return false;
            var parameters = source.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            return TryReadOpenIsoTrim(face.Surface, parameters, out first, out last);
        }
    }
}
