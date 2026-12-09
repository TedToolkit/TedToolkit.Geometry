// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the straight round with a retained concentric inner bend in SolidCore's blend insertion.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundOuterLPrism(Brep body, BrepEdgeRound selection, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        rounded = null;
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Shells.Length) != (9, 21, 14, 2) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
            return false;
        var guide = body.GetEdge(selection.Edge);
        if (guide is not { Curve: LineSegment3d, CurveLabel: null, MassAttribute: null, RayTraversalIsReversed: false } ||
            guide.Interval != new ParameterInterval(0, 1) || guide.StartVertex is not { } start ||
            guide.EndVertex is not { } end || start == end || body.GetVertex(start).MassAttribute is not null ||
            body.GetVertex(end).MassAttribute is not null ||
            body.GetRadialEdgeUses(selection.Edge) is not [var left, var right] || left.Face == right.Face)
            return false;
        var origin = body.GetVertex(start).Point;
        var finish = body.GetVertex(end).Point;
        var displacement = finish.OffsetFrom(origin);
        if (!displacement.TryNormalizeDirection(out var axis) || !FollowsBoxSegment(guide, origin, finish, tolerance))
            return false;

        try
        {
            if (!body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            var material = body.Shells.ToArray().Single(shell => body.GetRegion(shell.Region) is { IsExterior: false, IsVoid: false });
            var planar = new List<PlanarTaperFace>(8);
            BrepFace? inner = null;
            foreach (var use in material.Faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = body.GetFace(use.Face);
                if (face is not { Loops.Length: 1, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null })
                    return false;
                if (face.SurfaceLabel is CylinderFaceLabel)
                {
                    if (inner is not null)
                        return false;
                    inner = face;
                }
                else
                {
                    if (face is not { Plane: not null, SurfaceLabel: null } || !TryReadPlanarRoundFace(body, use, tolerance, out var plane))
                        return false;
                    planar.Add(plane);
                }
            }
            if (inner is not { SurfaceLabel: CylinderFaceLabel cylinder } || planar.Count != 8 ||
                !(selection.Radius > cylinder.Radius + 8 * tolerance) ||
                !inner.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)) ||
                !PositiveWeights(inner.Surface.Weights) ||
                planar.SingleOrDefault(face => face.Id == left.Face) is not { Uses.Length: 4 } first ||
                planar.SingleOrDefault(face => face.Id == right.Face) is not { Uses.Length: 4 } second ||
                !AllAffine(first) || !AllAffine(second))
                return false;
            var planes = planar.ToArray();
            if (!TryReadPlanarRoundCap(body, planes, first, second, selection.Edge, start, out var capA) ||
                !TryReadPlanarRoundCap(body, planes, first, second, selection.Edge, end, out var capB) ||
                capA.Face.Id == capB.Face.Id || axis.Dot(capA.Face.Inward) < 1 - AngularRoundoff ||
                -axis.Dot(capB.Face.Inward) < 1 - AngularRoundoff ||
                ReadOpenRoundSide(first, second, capA.FirstEnd, capA.SecondEnd, origin) != 1 ||
                ReadOpenRoundSide(first, second, capB.FirstEnd, capB.SecondEnd, finish) != 1 ||
                Math.Abs(first.Inward.Dot(second.Inward)) > AngularRoundoff ||
                !TryBuildStraightBlendSection(first, second, origin, finish, axis, 1, selection.Radius, false, tolerance,
                    out var section, out var label) || label is null ||
                !OuterLPrismAxesAgree(label, cylinder, inner.Surface, tolerance))
                return false;

            var cutA = CutOpenRoundEnd(section, axis, capA, origin);
            var cutB = CutOpenRoundEnd(section, axis, capB, finish);
            var u = new ParameterInterval(0, 1);
            var round = new BSplineSurface(1, section.Degree, [.. cutA.ControlPoints, .. cutB.ControlPoints],
                [u.Min, u.Min, u.Max, u.Max], section.Knots, [.. section.Weights, .. section.Weights]);
            for (var i = 0; i < cutA.ControlPoints.Length; i++)
                if (!(cutB.ControlPoints[i].OffsetFrom(cutA.ControlPoints[i]).Dot(axis) > tolerance))
                    return false;
            if (!FitsOpenRoundEnd(body, capA, origin, cutA, BrepFacePointLocation.Interior, tolerance) ||
                !FitsOpenRoundEnd(body, capB, finish, cutB, BrepFacePointLocation.Interior, tolerance) ||
                !FitsOpenRail(body, first, round.CreateIsoCurveAtV(round.DomainV.Start), capA.FirstEdge, capB.FirstEdge, tolerance) ||
                !FitsOpenRail(body, second, round.CreateIsoCurveAtV(round.DomainV.End), capA.SecondEdge, capB.SecondEdge, tolerance) ||
                !round.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)) ||
                !OuterLPrismClearsRetainedFaces(body, planes, first, second, capA, capB, inner, round, origin, tolerance, cancellationToken))
                return false;
            foreach (var id in InnerLPrismEndEdges(capA, capB))
            {
                var edge = body.GetEdge(id);
                if (edge.CurveLabel is not null || edge.IsNativeBareLine is true && edge.NativeLineBasis is null ||
                    body.GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face ||
                    !body.TryBoundEdgeTrimGap(id, tolerance, out _, cancellationToken))
                    return false;
            }
            if (!TryAssembleOpenRound(body, selection.Edge, start, end, first, second, capA, capB, round, label,
                    out var assembled, preserveShortenedForms: true, clipAuthoredClocks: true) ||
                !TryRetainOuterLPrismMetadata(body, assembled, selection.Edge, start, end, out var candidate) ||
                !CertifyInnerLPrismRound(body, candidate, selection.Edge, capA, capB, tolerance, cancellationToken) ||
                !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            rounded = candidate;
            roundFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        bool AllAffine(PlanarTaperFace face)
        {
            foreach (var use in face.Uses)
            {
                var edge = body.GetEdge(use.Edge);
                if (edge.StartVertex is not { } a || edge.EndVertex is not { } b ||
                    !FollowsBoxSegment(edge, body.GetVertex(a).Point, body.GetVertex(b).Point, tolerance))
                    return false;
            }
            return true;
        }
    }

    private static bool OuterLPrismAxesAgree(CylinderFaceLabel outer, CylinderFaceLabel inner,
        BSplineSurface held, double reach)
    {
        var axis = new RoundedVector3d(outer.Frame.ZAxis);
        var innerAxis = new RoundedVector3d(inner.Frame.ZAxis);
        var innerOrigin = new RoundedVector3d(inner.Frame.Origin);
        var tilt = axis.Cross(innerAxis).ScaledLength().High;
        var offset = (new RoundedVector3d(inner.Frame.Origin) - new RoundedVector3d(outer.Frame.Origin)).Cross(axis)
            .ScaledLength().High;
        var extent = 0d;
        foreach (var point in held.ControlPoints)
            extent = Math.Max(extent, (new RoundedVector3d(point) - innerOrigin).Dot(innerAxis).Magnitude);
        return ((RoundedInterval)extent).TightMultiply(tilt).TightAdd(offset).High <= reach;
    }

    private static bool OuterLPrismClearsRetainedFaces(Brep body, PlanarTaperFace[] planes, PlanarTaperFace first,
        PlanarTaperFace second, PlanarTaperCap a, PlanarTaperCap b, BrepFace inner, BSplineSurface outer, Point3d origin,
        double tolerance, CancellationToken cancellationToken)
    {
        if (!a.FirstEnd.OffsetFrom(origin).TryNormalizeDirection(out var x) ||
            !a.SecondEnd.OffsetFrom(origin).TryNormalizeDirection(out var y))
            return false;
        var anchor = new RoundedVector3d(origin);
        var direction = new RoundedVector3d(x) + new RoundedVector3d(y);
        var separation = ((RoundedInterval)tolerance).TightMultiply(direction.ScaledLength()).TightMultiply(8).High;
        var high = double.NegativeInfinity;
        foreach (var point in outer.ControlPoints)
            high = Math.Max(high, (new RoundedVector3d(point) - anchor).Dot(direction).High);
        var limit = ((RoundedInterval)high).TightAdd(separation).High;
        if (!double.IsFinite(limit))
            return false;

        // The cap sections lie on the corner side of this plane. The held R3 net
        // and the actual lifted outer boundaries of the remaining planes lie on the far side.
        foreach (var point in inner.Surface.ControlPoints)
            if (!Clears(new RoundedVector3d(point)))
                return false;
        foreach (var planar in planes)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (planar.Id == first.Id || planar.Id == second.Id)
                continue;
            var cap = planar.Id == a.Face.Id ? a : planar.Id == b.Face.Id ? b : null;
            var plane = body.GetFace(planar.Id).Plane!;
            var zero = new RoundedVector3d(plane.Origin);
            var u = new RoundedVector3d(plane.AxisU);
            var v = new RoundedVector3d(plane.AxisV);
            foreach (var use in planar.Uses)
                if (use.Edge != cap?.FirstEdge && use.Edge != cap?.SecondEdge && !ClearsTrim(use.ParameterCurve, zero, u, v))
                    return false;
        }
        return true;

        bool Clears(RoundedVector3d point) => (point - anchor).Dot(direction).Low > limit;

        bool ClearsTrim(ICurve3d curve, RoundedVector3d zero, RoundedVector3d u, RoundedVector3d v)
        {
            switch (curve)
            {
                case BSplineCurve2d polynomial:
                    foreach (var point in polynomial.ControlPoints)
                        if (!Clears(zero + u * point.X + v * point.Y))
                            return false;
                    return true;
                case HomogeneousBSplineCurve2d rational:
                    foreach (var point in rational.ControlPoints)
                        if (!(point.Weight > 0 && double.IsFinite(point.Weight)) ||
                            !Clears(zero + u * ((RoundedInterval)point.Numerator.X).TightDivide(point.Weight) +
                                v * ((RoundedInterval)point.Numerator.Y).TightDivide(point.Weight)))
                            return false;
                    return true;
                case BSplineCurve spline when PositiveWeights(spline.Weights):
                    foreach (var point in spline.ControlPoints)
                        if (!Clears(zero + u * point.X + v * point.Y))
                            return false;
                    return true;
                case LineSegment3d segment:
                    return Clears(zero + u * segment.Start.X + v * segment.Start.Y) &&
                        Clears(zero + u * segment.End.X + v * segment.End.Y);
                default:
                    return false;
            }
        }
    }

    private static bool PositiveWeights(ReadOnlySpan<double> weights)
    {
        foreach (var weight in weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
        return true;
    }

    private static bool TryRetainOuterLPrismMetadata(Brep source, Brep assembled, BrepEdgeId guide,
        BrepVertexId start, BrepVertexId end, [NotNullWhen(true)] out Brep? retained)
    {
        retained = null;
        var vertices = assembled.Vertices.ToArray();
        vertices[start.Index] = source.GetVertex(start) with { Point = vertices[start.Index].Point };
        vertices[end.Index] = source.GetVertex(end) with { Point = vertices[end.Index].Point };
        var edges = assembled.Edges.ToArray();
        var oldGuide = source.GetEdge(guide);
        var newGuide = edges[guide.Index];
        if (newGuide.Interval != oldGuide.Interval || newGuide.Curve is not BSplineCurve { Degree: 1, ControlPoints: [var p, var q] } ||
            p == q || newGuide.StartVertex != start || newGuide.EndVertex != end)
            return false;
        edges[guide.Index] = oldGuide with { Curve = new LineSegment3d(p, q) };

        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < source.Edges.Length; i++)
        {
            if (i == guide.Index || source.GetAuthoredRadialUses(i) is not { } authored)
                continue;
            var mapped = new BrepEdgeUseReference[authored.Length];
            for (var j = 0; j < authored.Length; j++)
            {
                var use = authored[j];
                var from = source.GetLoop(source.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                var loop = assembled.GetLoop(assembled.GetFace(use.Face).Loops[use.LoopIndex]);
                var match = -1;
                for (var k = 0; k < loop.TrimCount; k++)
                {
                    var trim = loop.GetTrim(k);
                    if (trim.Edge != from.Edge || trim.IsReversed != from.IsReversed)
                        continue;
                    if (match != -1)
                        return false;
                    match = k;
                }
                if (match < 0)
                    return false;
                mapped[j] = use with { TrimIndex = match };
            }
            radial[i] = mapped;
        }
        retained = new(vertices, edges, assembled.Loops.ToArray(), assembled.Faces.ToArray(), assembled.Shells.ToArray(),
            assembled.Regions.ToArray(), radial, tolerance: source.Tolerance);
        return true;
    }
}
