// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/flush_contact.rs in SolidCore.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static bool DoFlushFacesOverlap(FlushPlanarFace tool, FlushPlanarFace target, double planeTolerance)
    {
        if (tool.Bounds.MinimumDistanceTo(target.Bounds) > planeTolerance)
            return false;
        if (tool.ReadInteriorProbe() is { } toolProbe && target.ContainsStrictly(toolProbe))
            return true;
        if (target.ReadInteriorProbe() is { } targetProbe && tool.ContainsStrictly(targetProbe))
            return true;

        return FlushEdgesEnterFace(tool, target, planeTolerance) || FlushEdgesEnterFace(target, tool, planeTolerance);
    }

    private static bool FlushEdgesEnterFace(FlushPlanarFace source, FlushPlanarFace target, double planeTolerance)
    {
        foreach (var edge in source.Edges)
        {
            if (edge.Bounds.MinimumDistanceTo(target.Bounds) > planeTolerance)
                continue;

            var curve = edge.Edge.Curve;
            var interval = edge.Edge.Interval;
            if (target.ContainsStrictly(curve.Evaluate(interval.Min)) ||
                target.ContainsStrictly(curve.Evaluate(interval.Max, SplineKnotSide.Left)))
                return true;
            if (edge.IsPoint)
                continue;

            var cuts = new SortedSet<double> { interval.Min, interval.Max };
            foreach (var other in target.Edges)
            {
                if (edge.Bounds.MinimumDistanceTo(other.Bounds) > planeTolerance)
                    continue;
                if (other.IsPoint)
                {
                    var point = other.Edge.Curve.Evaluate(other.Edge.Interval.Min);
                    var solutions = BrepCurveGeometry.SolvePoint(edge.Edge, point,
                        new(CurvePointQuery.Intersect, planeTolerance, SingleResult: false));
                    foreach (var solution in solutions)
                    {
                        AddSourceCut(solution.Parameters.Min);
                        if (solution.IsRange)
                            AddSourceCut(solution.Parameters.Max);
                    }
                    continue;
                }

                var first = edge.Carrier;
                var second = other.Carrier;
                // An identical carrier covers the complete first interval and needs no extra cut.
                if (ReferenceEquals(first, second))
                    continue;

                var hits = first.IntersectCurve(second, planeTolerance);
                foreach (var hit in hits.Points)
                    AddCut(hit.FirstParameter);
                foreach (var hit in hits.LinearOverlaps.Concat(hits.CurvedOverlaps))
                {
                    AddCut(hit.FirstParameters.Min);
                    AddCut(hit.FirstParameters.Max);
                }
            }

            var last = interval.Min;
            var epsilon = 1e-9 * interval.Length;
            foreach (var cut in cuts)
            {
                if (cut - last > epsilon && target.ContainsStrictly(curve.Evaluate(double.Lerp(last, cut, .5))))
                    return true;
                last = cut;
            }

            void AddCut(double parameter)
            {
                foreach (var sourceParameter in edge.ReadSourceParameters(parameter))
                    AddSourceCut(sourceParameter);
            }

            void AddSourceCut(double parameter)
            {
                if (double.IsFinite(parameter) && interval.Min < parameter && parameter < interval.Max)
                    cuts.Add(parameter);
            }
        }
        return false;
    }

    private sealed class FlushPlanarFace
    {
        private readonly Brep _body;
        private readonly BrepFace _face;
        private readonly BrepVertexId[] _vertices;
        private readonly PreparedBrepRayQueries _preparation;
        private readonly BrepFaceId _id;
        private readonly PlanarSurface3d? _plane;
        private readonly double _tolerance;
        private FlushBoundaryEdge[]? _edges;

        internal FlushPlanarFace(Brep body, BrepFaceId id, Vector3d normal, Point3d centroid,
            Bounds3d bounds, PreparedBrepRayQueries preparation)
        {
            _body = body;
            _face = body.GetFace(id);
            _id = id;
            _preparation = preparation;
            _tolerance = Math.Max(body.Tolerance, _face.Tolerance);
            _vertices = body.GetFaceBoundary(_face).Vertices;
            _plane = _face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(_face.Surface, relativeTolerance: 0);
            Normal = normal;
            Centroid = centroid;
            Bounds = bounds;
        }

        internal Vector3d Normal { get; }
        internal Point3d Centroid { get; }
        internal Bounds3d Bounds { get; }

        internal FlushBoundaryEdge[] Edges => _edges ??= _body.GetFaceBoundary(_face).Edges.Select(id =>
            new FlushBoundaryEdge(_body.GetEdge(id), _body.GetEdgeBounds(id, BrepBoundsMode.Tight)))
            .Where(edge => edge.Bounds.IsValid).ToArray();

        private FaceUvRegion Region => _preparation.ReadRegion(_id);

        internal bool ContainsStrictly(Point3d point)
        {
            var projected = point.Along(Normal, -Normal.Dot(point.OffsetFrom(Centroid)));
            if (!projected.IsFinite || !Bounds.Contains(projected, _tolerance))
                return false;

            var surface = _face.Surface;
            var domain = surface.ActiveSurfaceBounds;
            Point2d uv;
            if (_plane is not null)
                uv = _plane.GetParameters(projected);
            else if (surface.TryDropPoint(projected, out var drop, domain, SurfacePointDropMode.OnSurface, _tolerance))
                uv = drop.Parameters;
            else
                return false;

            if (!domain.Contains(uv))
                return false;

            var (witness, du, dv) = surface.EvaluateForTrim(uv);
            if (_plane is null && witness.OffsetFrom(projected).Length > _tolerance)
                return false;

            foreach (var id in _vertices)
            {
                var vertex = _body.GetVertex(id);
                if (vertex.Point.OffsetFrom(projected).Length <= Math.Max(vertex.Tolerance, _tolerance))
                    return false;
            }

            foreach (var edge in Edges)
            {
                var tolerance = Math.Max(edge.Edge.Tolerance, _tolerance);
                if (edge.Bounds.Contains(projected, tolerance) &&
                    BrepCurveGeometry.SolvePoint(edge.Edge, projected,
                        new(CurvePointQuery.Intersect, tolerance, SingleResult: true)).Length != 0)
                    return false;
            }

            var tolU = du.Length < 1e-12 ? domain.Width / 100 : _tolerance / du.Length;
            var tolV = dv.Length < 1e-12 ? domain.Height / 100 : _tolerance / dv.Length;
            return Region.FindBoundaryTrim(uv, Math.Min(tolU, tolV)) is null && Region.IsInterior(uv);
        }

        internal Point3d? ReadInteriorProbe()
        {
            if (ContainsStrictly(Centroid))
                return Centroid;

            var surface = _face.Surface;
            var chart = surface.ActiveSurfaceBounds;
            for (var axis = 0; axis < 2; axis++)
            {
                var fixedU = axis == 1;
                var fixedRange = fixedU ? chart.U : chart.V;
                var range = fixedU ? chart.V : chart.U;
                for (var i = 0; i < 20; i++)
                {
                    var coordinate = fixedRange.Evaluate(i / 21d);
                    Point3d start = fixedU ? new(coordinate, range.Min, 0) : new(range.Min, coordinate, 0);
                    Point3d end = fixedU ? new(coordinate, range.Max, 0) : new(range.Max, coordinate, 0);
                    var uvCurve = new BSplineCurve(1, [start, end], [range.Min, range.Min, range.Max, range.Max]);
                    var trace = new CurveOnSurface(surface, uvCurve, chart);
                    var overlaps = new List<CurveSurfaceOverlap>();
                    Region.Clip(new(trace, trace), [], overlaps);
                    foreach (var overlap in overlaps)
                    {
                        var uv = trace.EvaluateUv(overlap.CurveParameters.Midpoint);
                        var sample = surface.Evaluate(uv.X, uv.Y);
                        if (ContainsStrictly(sample))
                            return sample;
                    }
                }
            }
            return null;
        }
    }

    private sealed class FlushBoundaryEdge(BrepEdge edge, Bounds3d bounds)
    {
        private BSplineCurve? _carrier;
        private bool _usesSourceClock;

        internal BrepEdge Edge => edge;
        internal Bounds3d Bounds => bounds;
        internal bool IsPoint => edge.Interval.Length == 0 || edge.Curve is Circle3d { Radius: 0 } or CircularArc3d { Circle.Radius: 0 };
        internal BSplineCurve Carrier => _carrier ??= CreateCarrier();

        private BSplineCurve CreateCarrier()
        {
            var curve = edge.Curve;
            var range = edge.Interval;
            if (BrepCurveGeometry.ReadExactAffineSpline(curve, range) is { } exact)
            {
                _usesSourceClock = true;
                return exact.Reparameterize(range);
            }

            // The rational representation of an angular conic uses a different clock.
            // Return intersection stations to the authored curve before testing intervals.
            return curve switch
            {
                Circle3d circle => new EllipticalArc3d(new(circle.Frame, circle.Radius, circle.Radius),
                    range.Min, PlanarConic.SweepForSpline(range)).ToBSplineCurve(),
                CircularArc3d arc => new CircularArc3d(arc.Circle, range.Min, range.Max).ToBSplineCurve(),
                Ellipse3d ellipse => new EllipticalArc3d(ellipse, range.Min, PlanarConic.SweepForSpline(range)).ToBSplineCurve(),
                EllipticalArc3d arc => new EllipticalArc3d(arc.Ellipse,
                    arc.StartAngleRadians + arc.SweepRadians * range.Min, arc.SweepRadians * range.Length).ToBSplineCurve(),
                Hyperbola3d hyperbola => hyperbola.WithDomain(range).ToBSplineCurve(),
                HermiteCurve3d hermite => hermite.ToBSplineCurve().Extract(range),
                _ => throw new NotSupportedException("A flush contact boundary requires an exact spline representation."),
            };
        }

        internal IEnumerable<double> ReadSourceParameters(double parameter)
        {
            var spline = Carrier;
            if (_usesSourceClock)
            {
                yield return parameter;
                yield break;
            }
            var point = spline.Evaluate(parameter);
            var tolerance = Math.Max(edge.Tolerance, 1e-10 * Math.Max(1, bounds.Size.Length));
            var solutions = BrepCurveGeometry.SolvePoint(edge, point,
                new(CurvePointQuery.Intersect, tolerance, SingleResult: false));
            if (solutions.Length == 0)
                throw new ArithmeticException("A flush boundary intersection could not be returned to its original parameter chart.");
            foreach (var solution in solutions)
            {
                yield return solution.Parameters.Min;
                if (solution.IsRange)
                    yield return solution.Parameters.Max;
            }
        }
    }
}
