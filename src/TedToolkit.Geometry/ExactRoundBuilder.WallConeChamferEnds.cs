// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the terminal sections of the wall/cone chamfer in SolidCore #19967.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct WallConeContact(double U, double V, Point3d Point)
    {
        internal Point2d Parameters => new(U, V);
        internal Point3d TrimPoint => new(U, V, 0);
    }

    private static bool TryCutWallConeEnds(Brep body, ChamferSurface3d definition, ProceduralBlendSurface3d form,
        PlanarSurface3d floor, CylinderFaceLabel cylinder, OpenCapSite first, OpenCapSite last, BrepVertexId start,
        BrepVertexId end, double tolerance, double contact, CancellationToken token,
        [NotNullWhen(true)] out OpenRoundEnd? near, [NotNullWhen(true)] out OpenRoundEnd? far)
    {
        near = far = null;
        var axis = cylinder.Frame.ZAxis;
        var core = cylinder.Frame.Origin;
        var floorNormal = floor.Normal.Dot(axis) > 0 ? floor.Normal : floor.Normal.Scale(-1);
        var chart = form.Domain;
        var net = form.NurbsForm;
        var netBudget = ((RoundedInterval)tolerance).TightSubtract(form.FormDeviationBound).Low;
        if (!(netBudget > 0) || !CertifyWallConeEndOrder(net, chart, floor.Origin, floorNormal, cylinder, tolerance) ||
            !Locate(definition, 0, onFloor: true, out var lowWall) ||
            !Locate(definition, 1, onFloor: true, out var lowCone) ||
            !Locate(definition, 0, onFloor: false, out var highWall) ||
            !Locate(definition, 1, onFloor: false, out var highCone) ||
            !SurfaceIntersections.TryTraceSurfacePlaneSectionWithFixedVEnds(definition, chart, floor,
                lowWall.Point, lowWall.Parameters, lowCone.Point, lowCone.Parameters, tolerance / 8, token, out var lower))
            return false;

        var cylindrical = body.GetFace(last.Id);
        var projector = new SurfaceProjector(cylindrical.Surface);
        Span<SurfaceIntersectionSample> stations = stackalloc SurfaceIntersectionSample[9];
        Point2d? hint = null;
        for (var i = 0; i < stations.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            WallConeContact at;
            if (i == 0)
                at = highWall;
            else if (i == stations.Length - 1)
                at = highCone;
            else if (!Locate(net, i / (double)(stations.Length - 1), onFloor: false, out at))
                return false;
            if (!projector.TryProject(at.Point, out var foot, tolerance / 10, hint))
                return false;
            hint = foot.Parameters;
            stations[i] = new(at.Point, at.Parameters, foot.Parameters);
        }
        if (!SurfaceIntersections.TryFitSplineTrace(net, cylindrical.Surface, stations, tolerance / 10,
                out var upper, cancellationToken: token) || upper.IsTangent ||
            !Build(first, start, lowWall, lowCone, lower.Curve, lower.SurfaceParameters, lower.PlaneParameters, out near) ||
            !Build(last, end, highWall, highCone, upper.Curve, upper.FirstParameters, upper.SecondParameters, out far))
            return false;
        return true;

        bool Locate(ISurface3d surface, double cross, bool onFloor, out WallConeContact foot)
        {
            foot = default;
            var left = chart.U.Min;
            var right = chart.U.Max;
            if (!(Residual(surface.Evaluate(left, cross), onFloor) < -contact &&
                  Residual(surface.Evaluate(right, cross), onFloor) > contact))
                return false;
            for (var i = 0; i < 60; i++)
            {
                var middle = double.Lerp(left, right, .5);
                if (!(left < middle && middle < right))
                    break;
                var residual = Residual(surface.Evaluate(middle, cross), onFloor);
                if (!double.IsFinite(residual))
                    return false;
                if (residual < 0)
                    left = middle;
                else
                    right = middle;
            }
            var u = double.Lerp(left, right, .5);
            var point = surface.Evaluate(u, cross);
            if (!(Math.Abs(Residual(point, onFloor)) <= contact / 8))
                return false;
            foot = new(u, cross, point);
            return true;
        }

        double Residual(Point3d point, bool onFloor) => onFloor
            ? point.OffsetFrom(floor.Origin).Dot(floorNormal)
            : point.OffsetFrom(core).Cross(axis).Length - cylinder.Radius;

        bool Build(OpenCapSite cap, BrepVertexId vertex, WallConeContact a, WallConeContact b, BSplineCurve cut,
            BSplineCurve onChamfer, BSplineCurve onCap, [NotNullWhen(true)] out OpenRoundEnd? section)
        {
            section = null;
            var face = body.GetFace(cap.Id);
            if (!TryReadWallConeFaceDomain(face, out var domain) ||
                !TryHoldWallConeContact(body, cap, vertex, cap.First, a.Point, contact, out var firstClip, out var firstPoint, out var firstUv) ||
                !TryHoldWallConeContact(body, cap, vertex, cap.Second, b.Point, contact, out var lastClip, out var lastPoint, out var lastUv))
                return false;

            cut = WithOpenTrimEnds(cut, firstPoint, lastPoint);
            onChamfer = WithOpenTrimEnds(onChamfer, a.TrimPoint, b.TrimPoint);
            onCap = WithOpenTrimEnds(onCap, firstUv, lastUv);
            var previous = chart.V.Min;
            foreach (var control in onChamfer.ControlPoints)
            {
                if (!(chart.U.Contains(control.X) && chart.V.Contains(control.Y) && control.Y >= previous))
                    return false;
                previous = control.Y;
            }
            if (!BoundWallConeLift(cut, onChamfer, net, chart, netBudget, token) ||
                !BoundWallConeLift(cut, onCap, face.Surface, domain, tolerance, token) ||
                !FitsWallConeTrim(body, cap.Id, face, cut, onCap, domain, cap.First, cap.Second, tolerance, contact, token))
                return false;
            section = new(cap.Id, cap.Loop, cap.First, cap.Second, cut, onChamfer, onCap, firstClip, lastClip,
                UsesHeldEndClocks: true);
            return true;
        }
    }

    private static bool TryHoldWallConeContact(Brep body, OpenCapSite cap, BrepVertexId vertex, BrepEdgeId id, Point3d point,
        double contact, out OpenRoundShortening kept, out Point3d coordinate, out Point3d capUv)
    {
        kept = default;
        coordinate = capUv = default;
        var edge = body.GetEdge(id);
        var atStart = edge.StartVertex == vertex;
        if (edge.MassAttribute is not null || !atStart && edge.EndVertex != vertex ||
            edge.Curve.SolvePoint(point, new(CurvePointQuery.Intersect, contact / 8), edge.Interval) is not [var hit] ||
            hit.IsRange || !(edge.Interval.Min < hit.Parameters.Min && hit.Parameters.Min < edge.Interval.Max) ||
            !CurveGapQueries.TryBoundPointDistance(hit.Point, point, out var gap) || !(gap <= contact / 8))
            return false;
        var parameters = body.GetLoop(cap.Loop).Edges.ToArray().Single(use => use.Edge == id).ParameterCurve;
        if (parameters is null)
            return false;
        var clock = hit.Parameters.Min;
        coordinate = hit.Point;
        capUv = parameters.Evaluate(clock, hit.Side);
        var held = atStart ? new ParameterInterval(clock, edge.Interval.Max) : new ParameterInterval(edge.Interval.Min, clock);
        kept = new(edge.Curve, parameters, held, PreserveRayTraversal: true);
        return coordinate.IsFinite && capUv.IsFinite;
    }

    private static bool CertifyWallConeEndOrder(BSplineSurface net, Bounds2d chart, Point3d floor, Vector3d floorNormal,
        CylinderFaceLabel cylinder, double tolerance)
    {
        // Equal unit weights and the two transverse controls make every fixed-U
        // ruling affine. The derivative control hull proves each terminal equation
        // strictly rises along U and the middle ruling separates the two roots.
        var points = net.ControlPoints;
        var knots = net.KnotsU;
        var radialOrigin = new RoundedVector3d(cylinder.Frame.Origin);
        var floorOrigin = new RoundedVector3d(floor);
        var normal = new RoundedVector3d(floorNormal);
        var axis = new RoundedVector3d(cylinder.Frame.ZAxis);
        var radial = (new RoundedVector3d(points[0]) - radialOrigin).Cross(axis);
        var derivative = default(RoundedVector3d);
        var hasDerivative = false;
        for (var i = 0; i < net.ControlPointCountU; i++)
        for (var j = 0; j < 2; j++)
        {
            var current = new RoundedVector3d(points[2 * i + j]);
            radial = Hull(radial, (current - radialOrigin).Cross(axis));
            if (i + 1 == net.ControlPointCountU)
                continue;
            var width = ((RoundedInterval)knots[i + net.DegreeU + 1]).TightSubtract(knots[i + 1]);
            if (!(width.Low > 0))
                return false;
            var step = (new RoundedVector3d(points[2 * i + j + 2]) - current) *
                ((RoundedInterval)net.DegreeU).TightDivide(width);
            derivative = hasDerivative ? Hull(derivative, step) : step;
            hasDerivative = true;
        }
        if (!hasDerivative || !(derivative.Dot(normal).Low > 0 && radial.Dot(derivative.Cross(axis)).Low > 0))
            return false;

        var first = net.CreateIsoCurveAtU(chart.U.Min).ControlPoints;
        var middle = net.CreateIsoCurveAtU(chart.U.Midpoint).ControlPoints;
        var last = net.CreateIsoCurveAtU(chart.U.Max).ControlPoints;
        if (!last[0].OffsetFrom(cylinder.Frame.Origin).Cross(cylinder.Frame.ZAxis).TryNormalizeDirection(out var radialTest))
            return false;
        var test = new RoundedVector3d(radialTest);
        var testLength = test.ScaledLength();
        for (var j = 0; j < 2; j++)
        {
            var a = new RoundedVector3d(first[j]);
            var m = new RoundedVector3d(middle[j]);
            var b = new RoundedVector3d(last[j]);
            if (!((a - floorOrigin).Dot(normal).High < -tolerance &&
                  (m - floorOrigin).Dot(normal).Low > tolerance &&
                  (m - radialOrigin).Cross(axis).ScaledLength().High < cylinder.Radius - tolerance &&
                  (b - radialOrigin).Cross(axis).Dot(test).Low > ((RoundedInterval)cylinder.Radius + tolerance).TightMultiply(testLength).High))
                return false;
        }
        return true;

        static RoundedVector3d Hull(RoundedVector3d a, RoundedVector3d b) =>
            new(a.X.Hull(b.X), a.Y.Hull(b.Y), a.Z.Hull(b.Z));
    }
}
