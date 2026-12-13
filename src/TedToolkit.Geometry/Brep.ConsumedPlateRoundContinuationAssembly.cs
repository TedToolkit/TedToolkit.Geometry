// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool AssemblePlateRoundContinuation(PlateRoundContinuation site, BrepFace replacement, PlateRoundMitre mitre,
        Point3d nearTop, Point3d farTop, Point3d bottomStart, Vector3d extrusion, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var vertices = _vertices.ToArray();
        vertices[site.NearTop.Index] = vertices[site.NearTop.Index] with { Point = nearTop };
        vertices[site.FarTop.Index] = vertices[site.FarTop.Index] with { Point = farTop };
        var faces = _faces.ToArray();
        faces[site.SecondRound.Index] = replacement;
        var edges = _edges.ToArray();
        var loops = _loops.ToArray();
        var domain = replacement.Surface.ActiveSurfaceBounds;
        var farU = UAt(GetVertex(site.FarBottom).Point);

        if (!ClipRail(site.FirstRail, site.NearTop, nearTop) || !ClipRail(site.FarRail, site.FarTop, farTop))
            return false;
        var guide = GetEdge(site.Guide);
        var first = vertices[guide.StartVertex!.Value.Index].Point;
        var last = vertices[guide.EndVertex!.Value.Index].Point;
        var guideCurve = new LineSegment3d(first, last).ToBSplineCurve().Reparameterize(guide.Interval);
        var oldArc = GetEdge(site.EndArc);
        var arcCurve = replacement.Surface.CreateIsoCurveAtU(farU);
        if (oldArc.StartVertex == site.FarBottom)
            arcCurve = arcCurve.Reverse();
        arcCurve = arcCurve.Reparameterize(oldArc.Interval);
        RewriteCurve(site.Guide, guideCurve);
        RewriteCurve(site.EndArc, arcCurve);
        RewriteCurve(site.Joint, mitre.Curve);
        if (!AffineSurfaceChart.TryCreate(GetFace(site.Cap).Surface, out var capChart) ||
            !ExactRoundBuilder.TryProjectStraightCliffTrim(guideCurve, capChart, tolerance, out var guideOnCap) ||
            !AffineSurfaceChart.TryCreate(GetFace(site.FarWall).Surface, out var farChart) ||
            !ExactRoundBuilder.TryProjectStraightCliffTrim(arcCurve, farChart, tolerance, out var arcOnWall))
            return false;

        Rewrite(site.Cap, site.Guide, guideOnCap);
        Rewrite(site.FarWall, site.EndArc, arcOnWall);
        Rewrite(site.FirstRound, site.Joint, mitre.OnFirst);
        foreach (var use in GetLoop(GetFace(site.SecondRound).Loops[0]).Edges)
        {
            ICurve3d uv = use.Edge == site.Joint ? mitre.OnSecond : new BSplineCurve2d(1,
                [ChartPoint(edges[use.Edge.Index].StartVertex!.Value), ChartPoint(edges[use.Edge.Index].EndVertex!.Value)],
                [edges[use.Edge.Index].Interval.Min, edges[use.Edge.Index].Interval.Min,
                    edges[use.Edge.Index].Interval.Max, edges[use.Edge.Index].Interval.Max]);
            Rewrite(site.SecondRound, use.Edge, uv);
        }

        var body = new Brep(vertices, edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        if (!body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        foreach (var id in new[] { site.Guide, site.EndArc, site.Joint, site.FirstRail, site.FarRail })
            if (!body.TryBoundEdgeTrimGap(id, id == site.Joint ? 2 * tolerance : tolerance, out _, token))
                return false;
        result = body;
        return true;

        double UAt(Point3d point)
        {
            var fraction = point.OffsetFrom(bottomStart).Dot(extrusion) / extrusion.LengthSquared;
            return domain.U.Evaluate(Math.Clamp(fraction, 0, 1));
        }

        Point2d ChartPoint(BrepVertexId id) => new(UAt(vertices[id.Index].Point),
            id == site.NearTop || id == site.FarTop ? domain.V.Min : domain.V.Max);

        bool ClipRail(BrepEdgeId id, BrepVertexId moved, Point3d target)
        {
            var old = GetEdge(id);
            var origin = GetVertex(old.StartVertex!.Value).Point;
            var direction = GetVertex(old.EndVertex!.Value).Point.OffsetFrom(origin);
            var fraction = target.OffsetFrom(origin).Dot(direction) / direction.LengthSquared;
            var parameter = old.Interval.Evaluate(fraction);
            if (!(old.Interval.Min < parameter && parameter < old.Interval.Max) ||
                old.Curve.Evaluate(parameter).OffsetFrom(target).Length > tolerance)
                return false;
            var interval = old.StartVertex == moved ? new ParameterInterval(parameter, old.Interval.Max) :
                new ParameterInterval(old.Interval.Min, parameter);
            edges[id.Index] = (old with { Interval = interval }).WithNativeCarrier(old.IsNativeBareLine, old.NativeLineBasis);
            foreach (var use in GetRadialEdgeUses(id))
            {
                var loop = GetLoop(GetFace(use.Face).Loops[use.LoopIndex]);
                var trim = loop.GetTrim(use.TrimIndex).ParameterCurve;
                var source = trim is BoundedUvCurve clipped ? clipped.Source : trim;
                Rewrite(use.Face, id, new BoundedUvCurve(source, interval));
            }
            return true;
        }

        void RewriteCurve(BrepEdgeId id, BSplineCurve curve) => edges[id.Index] =
            (GetEdge(id) with { Curve = curve, CurveLabel = null }).WithNativeCarrier(null);

        void Rewrite(BrepFaceId face, BrepEdgeId id, ICurve3d uv)
        {
            foreach (var use in GetRadialEdgeUses(id))
            {
                if (use.Face != face)
                    continue;
                var loopId = GetFace(face).Loops[use.LoopIndex];
                var current = loops[loopId.Index];
                var trims = Enumerable.Range(0, current.TrimCount).Select(current.GetTrim).ToArray();
                trims[use.TrimIndex] = trims[use.TrimIndex] with { ParameterCurve = uv };
                loops[loopId.Index] = new(trims);
                return;
            }
            throw new ArithmeticException("The retained face does not own the rewritten edge occurrence.");
        }
    }
}
