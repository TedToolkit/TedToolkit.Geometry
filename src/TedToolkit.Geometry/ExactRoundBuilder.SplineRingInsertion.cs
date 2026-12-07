// Adapts the rail trim and intersection checks in SolidCore's blend/fillet_geom/p5.rs
// and blend/fillet_executive/session/insertion. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct SplineRingSupports(AffineSurfaceChart Plane, bool FirstIsCap);

    private static bool TryReadSplineRingSupports(Brep body, RingRail first, RingRail second, out SplineRingSupports supports)
    {
        supports = default;
        var a = body.GetFace(first.Face);
        var b = body.GetFace(second.Face);
        if (a.ProceduralBlend is not null || b.ProceduralBlend is not null)
            return false;
        var firstIsCap = AffineSurfaceChart.TryCreate(a.Surface, out var plane);
        var secondIsCap = AffineSurfaceChart.TryCreate(b.Surface, out var secondPlane);
        if (firstIsCap == secondIsCap)
            return false;
        if (secondIsCap)
            plane = secondPlane;
        var wall = firstIsCap ? second : first;
        var start = AtFraction(wall.Use.ParameterCurve, 0);
        var end = AtFraction(wall.Use.ParameterCurve, 1);
        var face = body.GetFace(wall.Face);
        var surface = Math.Abs(end.Y - start.Y) > Math.Abs(end.X - start.X) ? face.Surface.SwapUV() : face.Surface;
        // Check the entire control net. A sampled direction could conceal a varying ruling.
        var slack = RingRoundoff(surface.GetControlNetBounds());
        if (!TryReadExtrusionRate(surface, slack, out var direction) || !direction.TryNormalizeDirection(out var axis) ||
            axis.Cross(plane.Frame.ZAxis).Length > AngularRoundoff)
            return false;
        supports = new(plane, firstIsCap);
        return true;
    }

    private static bool SplinePlanarRailFits(Brep body, BrepFaceId face, BrepEdge rail, AffineSurfaceChart plane, double tolerance)
    {
        if (rail.Curve is not BSplineCurve curve)
            return false;
        var midpoint = curve.Evaluate(rail.Interval.Midpoint);
        if (body.ClassifyFaceUv(face, plane.ParametersOf(midpoint), tolerance).Location != BrepFacePointLocation.Interior)
            return false;

        var bounds = ControlHull(curve);
        var epsilon = RingRoundoff(bounds);
        var self = curve.IntersectSelf(epsilon, rail.Interval);
        var parameterSlack = 1e-9 * rail.Interval.Length;
        if (self.LinearOverlaps.Length != 0 || self.CurvedOverlaps.Length != 0 || self.Points.Any(hit =>
                Math.Abs(hit.FirstParameter - rail.Interval.Min) > parameterSlack ||
                Math.Abs(hit.SecondParameter - rail.Interval.Max) > parameterSlack))
            return false;

        foreach (var loopId in body.GetFace(face).Loops)
        {
            var loop = body.GetLoop(loopId);
            if (loop.Vertex is { } vertex && !ClearPoint(vertex))
                return false;
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.SingularVertex is { } singular && !ClearPoint(singular))
                    return false;
                if (trim.Edge is not { } id)
                    continue;
                var edge = body.GetEdge(id);
                if (!CanBoundRingCurve(edge.Curve))
                    return false;
                var boundary = BrepCurveGeometry.ToBoundedSpline(edge, tolerance);
                var visits = 32768;
                if (!Separate(curve, bounds, boundary, ControlHull(boundary), tolerance, 24, ref visits))
                    return false;
            }
        }
        return true;

        bool ClearPoint(BrepVertexId vertex) =>
            curve.SolvePointInSpans(body.GetVertex(vertex).Point,
                new CurvePointSearchOptions(CurvePointQuery.Intersect, tolerance, SingleResult: true), rail.Interval).Length == 0;

        static bool Separate(BSplineCurve a, Bounds3d ab, BSplineCurve b, Bounds3d bb, double tol, int depth, ref int visits)
        {
            if (ab.MinimumDistanceTo(bb) > tol + RingRoundoff(ab) + RingRoundoff(bb))
                return true;
            if (depth == 0 || --visits == 0)
                return false;
            if (ab.MaximumLength < bb.MaximumLength)
                (a, ab, b, bb) = (b, bb, a, ab);
            var interval = new ParameterInterval(a.DomainStart, a.DomainEnd);
            var middle = interval.Midpoint;
            if (!(middle > interval.Min && middle < interval.Max))
                return false;
            var left = a.Extract(new(interval.Min, middle));
            var right = a.Extract(new(middle, interval.Max));
            return Separate(left, ControlHull(left), b, bb, tol, depth - 1, ref visits) &&
                Separate(right, ControlHull(right), b, bb, tol, depth - 1, ref visits);
        }
    }

    private static bool SplineRingWallTrimsFit(RingSideEdit edit, Bounds2d domain)
    {
        var slack = 1e-12 * Math.Max(domain.Width, domain.Height);
        foreach (var loop in edit.Loops.Values)
        foreach (var trim in loop)
        {
            var curve = trim.ParameterCurve;
            if (!CanBoundRingCurve(curve))
                return false;
            var spline = BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), slack);
            foreach (var control in spline.ControlPoints)
                if (!domain.Contains(new Point2d(control.X, control.Y), slack))
                    return false;
        }
        return true;
    }

    private static bool CanBoundRingCurve(ICurve3d curve) => curve is BSplineCurve or LineSegment3d or Line3d or
        Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d or Polyline3d ||
        curve is HomogeneousBSplineCurve homogeneous && homogeneous.TryToBSplineCurve(out _);

    private static bool CheckSplineRingCapLoops(Brep body, BrepFaceId cap, BrepEdgeId rail)
    {
        var face = body.GetFace(cap);
        if (face.Loops.Length <= 1)
            return true;
        var changed = face.Loops.ToArray().Single(id => body.GetLoop(id).Edges.ToArray().Any(use => use.Edge == rail));
        var region = new FaceUvRegion(body, face.WithLoops([changed]));
        foreach (var loopId in face.Loops)
        {
            if (loopId == changed)
                continue;
            var loop = body.GetLoop(loopId);
            if (loop.Vertex.HasValue || loop.TrimCount == 0)
                return false;
            var witness = AtFraction(loop.GetTrim(0).ParameterCurve, .5);
            // Only the changed loop can move past another one. Its separation from the
            // old boundaries was already verified, so a point fixes the nesting.
            if (region.IsInterior(new(witness.X, witness.Y)) != (changed == face.Loops[0]))
                return false;
        }
        return true;
    }

    private static bool HasSplineRingClearance(Brep body, BrepFaceId first, BrepFaceId second, SplineRingSupports supports,
        RingSideEdit a, RingSideEdit b, Brep sheet, double tolerance)
    {
        var plane = supports.Plane;
        var wallEdge = sheet.Edges[supports.FirstIsCap ? 1 : 0];
        var wall = supports.FirstIsCap ? b.Face : a.Face;
        var round = sheet.Faces[0].Surface;
        var box = round.GetControlNetBounds();
        var slack = RingRoundoff(box);
        var height = plane.Frame.ToLocal(wallEdge.Curve.Evaluate(wallEdge.Interval.Min)).Z;
        var side = Math.Sign(height);
        var depth = Math.Abs(height);
        if (!(depth > 2 * tolerance))
            return false;
        // The round is between the cap plane and the cut on the extrusion. The
        // adjacent wall keeps the other side of its translation interval.
        foreach (var point in round.ControlPoints)
        {
            var z = side * plane.Frame.ToLocal(point).Z;
            if (z < -slack || z > depth + slack)
                return false;
        }
        foreach (var point in wall.Surface.ControlPoints)
            if (side * plane.Frame.ToLocal(point).Z < depth - tolerance)
                return false;

        for (var i = 0; i < body.Faces.Length; i++)
        {
            if (i == first.Index || i == second.Index)
                continue;
            var face = body.Faces[i];
            var other = face.Surface;
            var padding = tolerance + (face.ProceduralBlend?.FormDeviationBound ?? 0);
            var visits = 32768;
            if (!Separate(round, box, other, other.GetControlNetBounds(), padding, 26, ref visits))
                return false;
        }
        return true;

        static bool Separate(BSplineSurface a, Bounds3d ab, BSplineSurface b, Bounds3d bb, double tol, int depth, ref int visits)
        {
            if (ab.MinimumDistanceTo(bb) > tol + RingRoundoff(ab) + RingRoundoff(bb))
                return true;
            if (depth == 0 || --visits == 0)
                return false;
            if (ab.MaximumLength < bb.MaximumLength)
                (a, ab, b, bb) = (b, bb, a, ab);
            var domain = a.ActiveSurfaceBounds;
            var u = domain.U.Midpoint;
            var v = domain.V.Midpoint;
            var splitU = ControlHull(a.CreateIsoCurveAtV(v)).MaximumLength >= ControlHull(a.CreateIsoCurveAtU(u)).MaximumLength;
            var interval = splitU ? domain.U : domain.V;
            var middle = interval.Midpoint;
            if (!(middle > interval.Min && middle < interval.Max))
                return false;
            var l = new ParameterInterval(interval.Min, middle);
            var r = new ParameterInterval(middle, interval.Max);
            var left = a.Extract(splitU ? new(l, domain.V) : new(domain.U, l));
            var right = a.Extract(splitU ? new(r, domain.V) : new(domain.U, r));
            return Separate(left, left.GetControlNetBounds(), b, bb, tol, depth - 1, ref visits) &&
                Separate(right, right.GetControlNetBounds(), b, bb, tol, depth - 1, ref visits);
        }
    }

    private static Bounds3d ControlHull(BSplineCurve curve)
    {
        var bounds = Bounds3d.Empty;
        foreach (var point in curve.ControlPoints)
            bounds = bounds.Include(point);
        return bounds;
    }

    private static double RingRoundoff(Bounds3d box) => 256 * (double.BitIncrement(1d) - 1) *
        Math.Max(box.MaximumMagnitude, box.MaximumLength);
}
