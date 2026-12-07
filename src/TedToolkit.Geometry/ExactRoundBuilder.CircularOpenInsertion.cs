// Adapts the circular spine and tangent end ribs of SolidCore's
// blend/fillet_exact.rs and blend/fillet_geom/tangent_end_rib.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryInsertOpenCircularBlend(Brep body, BrepEdgeId selected, BrepVertexId start, BrepVertexId end,
        double radius, bool chamfer, double tolerance, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var original = body.GetEdge(selected);
        if (!body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) || body.Shells.Length != 2 ||
            !TryReadOpenCircle(original, tolerance / 8, out var circle, out var sweep))
            return false;
        var material = body.Shells[body.GetRegion(body.Shells[0].Region).IsVoid ? 1 : 0];
        if (material.Faces.Length != body.Faces.Length || !material.WireEdges.IsEmpty ||
            body.Shells[0].Faces.Length != body.Shells[1].Faces.Length)
            return false;
        var uses = body.GetRadialEdgeUses(selected);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face)
            return false;
        var planarSide = uses[0].Face;
        var cylindricalSide = uses[1].Face;
        if (!ReadPlane(planarSide, out var plane))
        {
            (planarSide, cylindricalSide) = (cylindricalSide, planarSide);
            if (!ReadPlane(planarSide, out plane))
                return false;
        }
        var source = body.GetFace(cylindricalSide);
        var surface = source.Surface;
        var cylinder = source.SurfaceLabel is CylinderFaceLabel label
            ? new CylinderSurface3d(label.Frame, label.Radius) : surface.RecognizeAnalyticSupport(tolerance) as CylinderSurface3d;
        if (source.ProceduralBlend is not null || cylinder is null ||
            !surface.LiesOnAnalyticSupport(cylinder) || Math.Abs(cylinder.Radius - circle.Radius) > tolerance / 8)
            return false;
        var center = cylinder.Frame.ToLocal(circle.Center);
        if (double.Hypot(center.X, center.Y) > tolerance / 8 || Math.Abs(plane.Chart.Frame.ToLocal(circle.Center).Z) > tolerance / 8)
            return false;
        var occurrence = uses[0].Face == cylindricalSide ? uses[0] : uses[1];
        var cylinderLoop = source.Loops[occurrence.LoopIndex];
        var cylinderUses = body.GetLoop(cylinderLoop).Edges.ToArray();
        var contactUse = cylinderUses.Single(use => use.Edge == selected);
        if (!TryReadOpenIsoTrim(surface, contactUse.ParameterCurve, out var sourceA, out var sourceB))
            return false;

        var axis = cylinder.Frame.ZAxis;
        var align = axis.Dot(circle.Frame.ZAxis);
        if (axis.Cross(circle.Frame.ZAxis).Length > AngularRoundoff)
            return false;
        if (align < 0)
            axis = axis.Scale(-1);
        var point = body.GetVertex(start).Point;
        var axisOrigin = cylinder.Frame.Origin;
        var onAxis = axisOrigin.Along(axis, point.OffsetFrom(axisOrigin).Dot(axis));
        var away = -plane.Inward.Dot(axis);
        if (plane.Inward.Cross(axis).Length > AngularRoundoff ||
            !Frame3d.TryCreateFromStep(onAxis.Along(axis, Math.CopySign(radius, away)), axis, point.OffsetFrom(onAxis),
                out var frame))
            return false;
        var axialLimits = ParameterInterval.Empty;
        foreach (var control in surface.ControlPoints)
            axialLimits = axialLimits.Include(control.OffsetFrom(onAxis).Dot(axis));
        var extension = Math.CopySign(radius, away);
        if (!(axialLimits.Min + tolerance < extension && extension < axialLimits.Max - tolerance))
            return false;
        var major = cylinder.Radius + radius;
        var quarter = ConicSplineForm.QuarterTurn;
        var seam = Math.Round(sweep / quarter) * quarter;
        if (seam is > 0 and < Math.Tau && Math.Abs(seam - sweep) <= Math.Min(AngularRoundoff, tolerance / (8 * major)))
            sweep = seam;
        if (!body.TryTraceRollingBallSpine(selected, radius, out var spine, tolerance / 16) ||
            !spine.TryEvaluate(original.Interval.Min, out var firstStation) ||
            firstStation.Center.OffsetFrom(frame.Origin.Along(frame.XAxis, major)).Length > tolerance / 4)
            return false;

        // The torus tube runs from inside to the plane when the sweep axis
        // points outside. With that axis the cone height increases in reverse.
        var cylinderFirst = (away > 0) != chamfer;
        var first = cylinderFirst ? cylindricalSide : planarSide;
        var second = cylinderFirst ? planarSide : cylindricalSide;
        if (!TryReadOpenCap(body, first, second, selected, start, out var capA) ||
            !TryReadOpenCap(body, first, second, selected, end, out var capB) || capA.Id == capB.Id ||
            !ReadPlane(capA.Id, out var planeA) || !ReadPlane(capB.Id, out var planeB))
            return false;

        IBrepFaceLabel blend = chamfer ? new ConeFaceLabel(frame, cylinder.Radius, -Math.CopySign(Math.PI / 4, away)) :
            new TorusFaceLabel(frame, major, radius, cylinderFirst ? Math.PI : Math.PI / 2);
        var limits = new Bounds2d(new ParameterInterval(0, sweep), new ParameterInterval(0, chamfer ? -extension : Math.PI / 2));
        var form = SurfaceSplineForm.Create(blend, limits).Spline;
        if (!TryFitCircularPlanarEnd(body, capA, planeA, start, frame, blend, limits, form, true, cylinderFirst, tolerance, out var a) ||
            !TryFitCircularPlanarEnd(body, capB, planeB, end, frame, blend, limits, form, false, cylinderFirst, tolerance, out var b))
            return false;
        var firstTrim = (BSplineCurve)a.RoundTrim;
        var lastTrim = (BSplineCurve)b.RoundTrim;
        if (firstTrim.ControlPoints.ToArray().Max(p => p.X) >= lastTrim.ControlPoints.ToArray().Min(p => p.X))
            return false;

        var v = form.ActiveSurfaceBounds.V;
        var cylRail = cylinderFirst
            ? form.CreateIsoCurveAtV(v.Min, new(firstTrim.ControlPoints[0].X, lastTrim.ControlPoints[0].X))
            : form.CreateIsoCurveAtV(v.Max, new(firstTrim.ControlPoints[^1].X, lastTrim.ControlPoints[^1].X));
        var planeRail = cylinderFirst
            ? form.CreateIsoCurveAtV(v.Max, new(firstTrim.ControlPoints[^1].X, lastTrim.ControlPoints[^1].X))
            : form.CreateIsoCurveAtV(v.Min, new(firstTrim.ControlPoints[0].X, lastTrim.ControlPoints[0].X));
        var cylEdgeA = cylinderFirst ? capA.First : capA.Second;
        var cylEdgeB = cylinderFirst ? capB.First : capB.Second;
        if (!TryTrimOpenCylinderRail(body, cylindricalSide, cylinderLoop, selected, cylEdgeA, cylEdgeB, cylinderUses, sourceA, sourceB,
                cylRail, cylinderFirst ? (a.First, b.First) : (a.Second, b.Second), tolerance, out var cylinderRail) ||
            !FitsOpenCircularPlanarRail(body, plane, selected, cylinderFirst ? capA.Second : capA.First,
                cylinderFirst ? capB.Second : capB.First, planeRail, tolerance) ||
            !ClearsOpenRoundFaces(body, first, second, capA.Id, capB.Id, form, tolerance, blend as TorusFaceLabel))
            return false;
        var planarRail = PlanarRoundRail(plane);
        return TryAssembleOpenRound(body, selected, start, end, cylinderFirst ? cylinderRail : planarRail,
            cylinderFirst ? planarRail : cylinderRail, a, b, form, blend, out rounded);

        bool ReadPlane(BrepFaceId id, [NotNullWhen(true)] out PlanarTaperFace? planar)
        {
            planar = null;
            if (body.GetFace(id).ProceduralBlend is not null)
                return false;
            foreach (var use in material.Faces)
                if (use.Face == id)
                    return TryReadPlanarRoundFace(body, use, tolerance, out planar);
            return false;
        }
    }

    private static bool TryReadOpenCircle(BrepEdge edge, double tolerance, out Circle3d circle, out double sweep)
    {
        if (edge.Curve is CircularArc3d arc)
        {
            circle = arc.Circle;
            sweep = edge.Interval.Length;
            return sweep is > 0 and < Math.Tau;
        }
        var guide = edge.Curve as BSplineCurve;
        if (guide is null && edge.Curve is HomogeneousBSplineCurve homogeneous)
            homogeneous.TryToBSplineCurve(out guide);
        circle = default;
        sweep = 0;
        if (guide is null)
            return false;
        var piece = guide.Extract(edge.Interval);
        return piece.TryReadOffsetCircle(tolerance, out circle, out sweep) && sweep < Math.Tau &&
            HomogeneousBSplineCurve.MatchesConic(piece, circle.Frame, circle.Radius, circle.Radius);
    }

    private static bool TryFitCircularPlanarEnd(Brep body, OpenCapSite site, PlanarTaperFace cap, BrepVertexId vertex,
        Frame3d frame, IBrepFaceLabel blend, Bounds2d limits, BSplineSurface form, bool beginning, bool cylinderFirst, double tolerance,
        [NotNullWhen(true)] out OpenRoundEnd? result)
    {
        result = null;
        var point = body.GetVertex(vertex).Point;
        var local = frame.ToLocal(point);
        var roundAxis = frame.ZAxis;
        var radial = frame.XAxis.Scale(local.X).Add(frame.YAxis.Scale(local.Y));
        if (!radial.TryNormalizeDirection(out var outward) ||
            Math.Abs(cap.Chart.Frame.ToLocal(point).Z) > tolerance / 8 ||
            cap.Uses.Any(use => !IsStraightCapEdge(use.Edge)))
            return false;
        var radialPlane = Math.Abs(cap.Inward.Dot(outward)) <= AngularRoundoff &&
            Math.Abs(cap.Inward.Dot(roundAxis)) <= AngularRoundoff;
        if (!radialPlane && outward.Cross(cap.Inward).Length > AngularRoundoff)
            return false;
        var chart = cap.Chart;
        var plane = OpenBlendPlane(chart);
        var bounds = new Bounds2d(chart.U, chart.V);
        foreach (var control in form.ControlPoints)
            bounds = bounds.Include(chart.ParametersOf(control));
        var chamfer = blend is ConeFaceLabel;
        var (cut, trim, onCap) = radialPlane ? ReadRadialEnd() :
            blend is ConeFaceLabel cone ? ReadConicalEnd(cone) : ReadToroidalEnd((TorusFaceLabel)blend);
        if (trim.ControlPoints[0].Y > trim.ControlPoints[^1].Y)
            (cut, trim, onCap) = (cut.Reverse(), trim.Reverse(), onCap.Reverse());
        var endA = cut.ControlPoints[0];
        var endB = cut.ControlPoints[^1];
        var v = form.ActiveSurfaceBounds.V;
        var slack = OpenChartRoundoff(v);
        if (Math.Abs(trim.ControlPoints[0].Y - v.Min) > slack || Math.Abs(trim.ControlPoints[^1].Y - v.Max) > slack ||
            !FitsPlanarEndCut(body, cap, point, endA, endB, cut, tolerance, BrepFacePointLocation.Outside, rectangular: chamfer) ||
            !CheckEndEdge(site.First, site.FirstEnd, endA, cylinderFirst) ||
            !CheckEndEdge(site.Second, site.SecondEnd, endB, !cylinderFirst))
            return false;
        trim = WithOpenTrimEnds(trim, trim.ControlPoints[0] with { Y = v.Min }, trim.ControlPoints[^1] with { Y = v.Max });
        if (!radialPlane && !CheckCylindricalEndLift(form, trim, cut, tolerance))
            return false;
        var original = body.GetFace(cap.Id);
        var extendedBounds = new Bounds2d(chart.U, chart.V);
        foreach (var control in onCap.ControlPoints)
            extendedBounds = extendedBounds.Include(new Point2d(control.X, control.Y));
        var extended = new BrepFace(plane, extendedBounds, original.Loops.ToArray(), original.FirstSideIsReversed, original.MassAttribute);
        var extendedChart = cap with { Chart = ReadExtendedChart(extended) };
        result = new(cap.Id, cap.Loop, site.First, site.Second, cut, trim, onCap,
            ShortenPlanarOpenEdge(body, extendedChart, site.First, vertex, site.FirstEnd, endA),
            ShortenPlanarOpenEdge(body, extendedChart, site.Second, vertex, site.SecondEnd, endB), extended);
        return true;

        (BSplineCurve Curve, BSplineCurve Trim, BSplineCurve Cap) ReadRadialEnd()
        {
            // An axial plane through the guide center cuts the blend at a constant angular parameter.
            var domain = form.ActiveSurfaceBounds;
            var u = beginning ? domain.U.Min : domain.U.Max;
            var rib = form.CreateIsoCurveAtU(u);
            var trace = new LineSegment3d(new(u, domain.V.Min, 0), new(u, domain.V.Max, 0));
            // A concave round extends the cap beyond its original rectangle.
            // Project into the affine chart before choosing its enlarged bounds.
            var controls = Array.ConvertAll(rib.ControlPoints.ToArray(), point =>
            {
                var uv = chart.ParametersOf(point);
                return new Point3d(uv.X, uv.Y, 0);
            });
            var capCurve = new BSplineCurve(rib.Degree, controls, rib.Knots, rib.Weights);
            return (rib, trace.ToBSplineCurve().Reparameterize(new(rib.DomainStart, rib.DomainEnd)), capCurve);
        }

        (BSplineCurve Curve, BSplineCurve Trim, BSplineCurve Cap) ReadToroidalEnd(TorusFaceLabel torus)
        {
            var piece = SurfaceIntersections.FitInnerTangentTorusEnd(torus, limits, plane, bounds, beginning, cylinderFirst, tolerance / 4);
            return (piece.Curve, piece.TorusParameters, piece.PlaneParameters);
        }

        (BSplineCurve Curve, BSplineCurve Trim, BSplineCurve Cap) ReadConicalEnd(ConeFaceLabel cone)
        {
            var piece = SurfaceIntersections.FitInnerTangentConeEnd(cone, limits, plane, beginning, tolerance / 4);
            return (piece.Curve, piece.ConeParameters, piece.PlaneParameters);
        }

        bool IsStraightCapEdge(BrepEdgeId id)
        {
            var edge = body.GetEdge(id);
            return edge.StartVertex is { } a && edge.EndVertex is { } b &&
                FollowsBoxSegment(edge, body.GetVertex(a).Point, body.GetVertex(b).Point, tolerance);
        }

        bool CheckEndEdge(BrepEdgeId id, Point3d far, Point3d near, bool extends)
        {
            var edge = body.GetEdge(id);
            var direction = far.OffsetFrom(point);
            var move = near.OffsetFrom(point);
            if (!FollowsBoxSegment(edge, body.GetVertex(edge.StartVertex!.Value).Point, body.GetVertex(edge.EndVertex!.Value).Point, tolerance) ||
                !direction.TryNormalizeDirection(out var along) || move.Cross(along).Length > tolerance / 2)
                return false;
            var distance = move.Dot(along);
            return extends ? distance < -tolerance && along.Cross(roundAxis).Length <= AngularRoundoff :
                tolerance < distance && distance < direction.Length - tolerance;
        }

        static AffineSurfaceChart ReadExtendedChart(BrepFace face) =>
            AffineSurfaceChart.TryCreate(face.Surface, out var chart) ? chart :
                throw new ArithmeticException("The extended cap does not retain an affine chart.");
    }

    private static PlanarSurface3d OpenBlendPlane(AffineSurfaceChart chart)
    {
        var du = chart.Frame.XAxis.Scale(chart.AlongU / chart.U.Length);
        var dv = chart.Frame.XAxis.Scale(chart.AcrossV / chart.V.Length).Add(chart.Frame.YAxis.Scale(chart.AlongV / chart.V.Length));
        return new(chart.Frame.Origin.Along(du, -chart.U.Min).Along(dv, -chart.V.Min), du, dv);
    }

    private static bool TryTrimOpenCylinderRail(Brep body, BrepFaceId face, BrepLoopId rimLoop, BrepEdgeId selected, BrepEdgeId edgeA,
        BrepEdgeId edgeB, BrepEdgeUse[] uses, Point3d oldA, Point3d oldB, BSplineCurve rail,
        (OpenRoundShortening First, OpenRoundShortening Last) ends, double tolerance,
        [NotNullWhen(true)] out OpenRoundRail? result)
    {
        result = null;
        var support = body.GetFace(face);
        var surface = support.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var angularU = oldA.Y == oldB.Y;
        var angular = angularU ? domain.U : domain.V;
        var axial = angularU ? domain.V : domain.U;
        var angularKnots = angularU ? surface.KnotsU : surface.KnotsV;
        var oldAxial = angularU ? oldA.Y : oldA.X;
        var firstAngle = SnapOpenParameter(angularU ? oldA.X : oldA.Y, angular, angularKnots);
        var lastAngle = SnapOpenParameter(angularU ? oldB.X : oldB.Y, angular, angularKnots);
        if (firstAngle == lastAngle)
            return false;
        var bottom = Evaluate(firstAngle, axial.Min);
        var height = Evaluate(firstAngle, axial.Max).OffsetFrom(bottom);
        if (!height.TryNormalizeDirection(out var axis))
            return false;
        var newAxial = axial.Evaluate(rail.ControlPoints[0].OffsetFrom(bottom).Dot(axis) / height.Length);
        if (!(axial.Min < newAxial && newAxial < axial.Max) ||
            Evaluate(firstAngle, newAxial).OffsetFrom(rail.ControlPoints[0]).Length > tolerance / 4 ||
            Evaluate(lastAngle, newAxial).OffsetFrom(rail.ControlPoints[^1]).Length > tolerance / 4)
            return false;
        var railTrim = new LineSegment3d(Uv(firstAngle, newAxial), Uv(lastAngle, newAxial));
        if (!rail.FitsAlignedCurve(IsoCurve(firstAngle, lastAngle, newAxial, angularU), tolerance / 2) ||
            !ReadEndTrim(edgeA, firstAngle, ends.First.Edge, out var trimA) ||
            !ReadEndTrim(edgeB, lastAngle, ends.Last.Edge, out var trimB))
            return false;
        var middle = railTrim.Evaluate(.5);
        if (body.ClassifyFaceUv(face, new(middle.X, middle.Y), tolerance).Location != BrepFacePointLocation.Interior ||
            !ClearsOtherTrims())
            return false;
        result = new(face, rimLoop, (id, _) => id == edgeA ? trimA : id == edgeB ? trimB : railTrim);
        return true;

        bool ReadEndTrim(BrepEdgeId id, double angle, ICurve3d replacement, out LineSegment3d trim)
        {
            trim = default;
            var original = uses.Single(use => use.Edge == id).ParameterCurve;
            if (!TryReadOpenIsoTrim(surface, original, out var a, out var b))
                return false;
            var u = angularU ? a.X : a.Y;
            if ((angularU ? b.X : b.Y) != u || Math.Abs(u - angle) > OpenChartRoundoff(angularU ? domain.U : domain.V))
                return false;
            var rangeA = angularU ? a.Y : a.X;
            var rangeB = angularU ? b.Y : b.X;
            var p = replacement.Evaluate(replacement.DomainStart);
            var q = replacement.Evaluate(replacement.DomainEnd);
            if (Evaluate(angle, rangeA).OffsetFrom(p).Length <= tolerance / 4)
                rangeB = newAxial;
            else if (Evaluate(angle, rangeB).OffsetFrom(q).Length <= tolerance / 4)
                rangeA = newAxial;
            else
                return false;
            if (replacement is not LineSegment3d line)
                return false;
            trim = new(Uv(angle, rangeA), Uv(angle, rangeB));
            return line.ToBSplineCurve().FitsAlignedCurve(IsoCurve(rangeA, rangeB, angle, !angularU), tolerance / 2);
        }

        bool ClearsOtherTrims()
        {
            var a = Uv(firstAngle, oldAxial);
            var b = Uv(lastAngle, newAxial);
            var trim = new Bounds2d(new Point2d(a.X, a.Y), new Point2d(b.X, b.Y));
            foreach (var boundary in support.Loops)
            foreach (var use in body.GetLoop(boundary).Edges)
            {
                if (use.Edge == selected || use.Edge == edgeA || use.Edge == edgeB)
                    continue;
                var controls = OpenTrimControls(use.ParameterCurve);
                if (controls.Length == 0)
                    return false;
                var bounds = Bounds2d.Empty;
                foreach (var uv in controls)
                    bounds = bounds.Include(uv);
                if (trim.U.TryIntersect(bounds.U, out _) && trim.V.TryIntersect(bounds.V, out _))
                    return false;
            }
            return true;
        }

        Point3d Evaluate(double angle, double heightAt) =>
            angularU ? surface.Evaluate(angle, heightAt) : surface.Evaluate(heightAt, angle);

        Point3d Uv(double angle, double heightAt) =>
            angularU ? new(angle, heightAt, 0) : new(heightAt, angle, 0);

        BSplineCurve IsoCurve(double a, double b, double constant, bool alongU)
        {
            var range = new ParameterInterval(a, b);
            var curve = alongU ? surface.CreateIsoCurveAtV(constant, range) : surface.CreateIsoCurveAtU(constant, range);
            return a < b ? curve : curve.Reverse();
        }
    }

    private static bool FitsOpenCircularPlanarRail(Brep body, PlanarTaperFace face, BrepEdgeId selected, BrepEdgeId endA,
        BrepEdgeId endB, BSplineCurve rail, double tolerance)
    {
        foreach (var point in rail.ControlPoints)
            if (Math.Abs(face.Chart.Frame.ToLocal(point).Z) > tolerance)
                return false;
        var middle = rail.Evaluate(double.Lerp(rail.DomainStart, rail.DomainEnd, .5));
        if (body.ClassifyFaceUv(face.Id, face.Chart.ParametersOf(middle), tolerance).Location != BrepFacePointLocation.Interior)
            return false;
        for (var i = 0; i < face.Uses.Length; i++)
        {
            var id = face.Uses[i].Edge;
            if (id == selected || id == endA || id == endB)
                continue;
            var a = face.Corners[i];
            var b = face.Corners[(i + 1) % face.Corners.Length];
            var edge = body.GetEdge(id);
            if (!FollowsBoxSegment(edge, a, b, tolerance))
            {
                if (!rail.TryReadOffsetCircle(tolerance / 8, out var inner, out _) ||
                    !HomogeneousBSplineCurve.MatchesConic(rail, inner.Frame, inner.Radius, inner.Radius) ||
                    !TryReadOpenCircle(edge, tolerance / 8, out var rim, out _) ||
                    Math.Abs(rim.Radius - inner.Radius) <= rim.Center.OffsetFrom(inner.Center).Length + tolerance)
                    return false;
                continue;
            }
            if (!face.Inward.Cross(b.OffsetFrom(a)).TryNormalizeDirection(out var normal))
                return false;
            var test = new Plane3d(a, normal);
            if (rail.IntersectPlane(test, coplanarTolerance: tolerance).Any(hit => IsOnSegment(hit.Point, a, b, tolerance)))
                return false;
        }
        return true;
    }
}
