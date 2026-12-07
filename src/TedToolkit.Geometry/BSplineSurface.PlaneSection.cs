namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal SplinePlaneIntersection TracePlaneSection(Bounds2d domain, PlanarSurface3d plane, Bounds2d clip, double tolerance)
    {
        if (!plane.AxisU.TryNormalizeDirection(out var u) || !plane.AxisV.TryNormalizeDirection(out var v) ||
            !u.Cross(v).TryNormalizeDirection(out var normal))
            throw new ArithmeticException("The plane frame cannot be represented.");
        return new PlaneSectionSearch(this, domain, plane, clip, normal, tolerance, GetDropScale(plane.Origin)).Run();
    }

    private sealed partial class PlaneSectionSearch(BSplineSurface surface, Bounds2d domain, PlanarSurface3d plane,
        Bounds2d clip, Vector3d normal, double tolerance, double scale)
    {
        private readonly record struct PlaneField(Vector3d Normal, double Offset);
        private sealed record PlaneCell(Bounds2d Bounds, DropPatch Patch, int SpanU, int SpanV)
        {
            public RoundedSplineControl[]? LiftControls;
        }
        private sealed record SectionSegment(PlaneCell Cell, Func<double, Point2d> Read, bool Coincident);
        private readonly record struct SectionBoundary(PlaneCell Cell, ParameterInterval Range, bool Coincident);
        private readonly record struct SectionEdge(int Start, int End, SectionSegment Segment);

        private readonly List<Bounds2d> _coincident = [];
        private readonly List<SectionEdge> _edges = [];
        private readonly List<SurfaceIntersectionSample> _nodes = [];
        private readonly List<List<int>> _adjacent = [];
        private readonly List<SurfaceIntersectionSample> _points = [];
        private readonly List<SplinePlaneIntersectionCurve> _curves = [];
        private readonly Dictionary<(bool AlongU, double Across), List<SectionBoundary>> _boundarySegments = [];

        private double UTolerance => 128 * DropRoundoff * Math.Max(domain.U.MaximumMagnitude, domain.Width);
        private double VTolerance => 128 * DropRoundoff * Math.Max(domain.V.MaximumMagnitude, domain.Height);

        public SplinePlaneIntersection Run()
        {
            var u = ReadSpans(surface._knotsU, surface.DegreeU, domain.U);
            var v = ReadSpans(surface._knotsV, surface.DegreeV, domain.V);
            var coplanar = new PlaneCell?[u.Length, v.Length];
            var field = new PlaneField(normal, 0);
            var topologyIsResolved = false;
            var singleCell = u.Length == 1 && v.Length == 1;
            for (var i = 0; i < u.Length; i++)
                for (var j = 0; j < v.Length; j++)
                {
                    var bounds = new Bounds2d(u[i].Interval, v[j].Interval);
                    var patch = surface.CreateDropPatch(bounds, u[i].Span, v[j].Span, plane.Origin, scale, null);
                    var cell = new PlaneCell(bounds, patch, u[i].Span, v[j].Span);
                    var roundoff = Math.Min(tolerance / (scale * 8), 64 * DropRoundoff);
                    if (IsCoincident(patch, field, roundoff))
                    {
                        coplanar[i, j] = cell;
                        _coincident.Add(bounds);
                        continue;
                    }
                    if (TryTraceQuadraticSaddle(cell, field, roundoff))
                    {
                        topologyIsResolved = singleCell;
                        continue;
                    }
                    if (ReadSquaredSectionRoots(cell, field, roundoff) is { } roots)
                    {
                        topologyIsResolved = singleCell;
                        foreach (var root in roots)
                            Search(cell, patch, bounds, field, false, 0, root, squareRoot: true);
                    }
                    else
                        Search(cell, patch, bounds, field, false, 0);
                }
            for (var i = 0; i < u.Length; i++)
                for (var j = 0; j < v.Length; j++)
                    if (coplanar[i, j] is { } cell)
                        AddCoincidentCell(coplanar, cell, i, j);
            AssembleCurves();
            return new(_curves.ToArray(), _points.ToArray(), _coincident.ToArray(), topologyIsResolved);
        }

        private DropPatch ReadNaturalPlanePatch(PlaneCell cell, out Bounds2d bounds)
        {
            bounds = new(surface._knotsU[cell.SpanU], surface._knotsV[cell.SpanV],
                surface._knotsU[cell.SpanU + 1], surface._knotsV[cell.SpanV + 1]);
            return bounds == cell.Bounds ? cell.Patch :
                surface.CreateDropPatch(bounds, cell.SpanU, cell.SpanV, plane.Origin, scale, null);
        }

        private void AddCoincidentCell(PlaneCell?[,] cells, PlaneCell cell, int u, int v)
        {
            if (v == 0 || cells[u, v - 1] is null)
                AddEdgeSegment(cell, cell.Bounds, true, false, true);
            if (v + 1 == cells.GetLength(1) || cells[u, v + 1] is null)
                AddEdgeSegment(cell, cell.Bounds, true, true, true);
            if (u == 0 || cells[u - 1, v] is null)
                AddEdgeSegment(cell, cell.Bounds, false, false, true);
            if (u + 1 == cells.GetLength(0) || cells[u + 1, v] is null)
                AddEdgeSegment(cell, cell.Bounds, false, true, true);
            if (!plane.AxisV.Cross(normal).TryNormalizeDirection(out var acrossU) ||
                !normal.Cross(plane.AxisU).TryNormalizeDirection(out var acrossV))
                throw new ArithmeticException("A plane window edge cannot be represented.");
            TraceEdge(acrossU, plane.Evaluate(clip.U.Min, 0));
            TraceEdge(acrossU, plane.Evaluate(clip.U.Max, 0));
            TraceEdge(acrossV, plane.Evaluate(0, clip.V.Min));
            TraceEdge(acrossV, plane.Evaluate(0, clip.V.Max));

            void TraceEdge(Vector3d direction, Point3d point)
            {
                var offset = point.OffsetFrom(plane.Origin).Divide(scale).Dot(direction);
                var field = new PlaneField(direction, offset);
                if (!IsCoincident(cell.Patch, field, 64 * DropRoundoff))
                    Search(cell, cell.Patch, cell.Bounds, field, true, 0);
            }
        }

        private static bool IsCoincident(DropPatch patch, PlaneField field, double roundoff)
        {
            foreach (var control in patch.Controls)
                if (Math.Abs(control.Point.Dot(field.Normal) - field.Offset) > roundoff)
                    return false;
            return true;
        }

        private Point3d Evaluate(PlaneCell cell, Point2d uv)
        {
            var local = cell.Patch.Evaluate((uv.X - cell.Bounds.U.Min) / cell.Bounds.Width,
                (uv.Y - cell.Bounds.V.Min) / cell.Bounds.Height).Point;
            return Restore(local);
        }

        private Point3d Restore(Vector3d local) => new(
            Math.FusedMultiplyAdd(local.X, scale, plane.Origin.X),
            Math.FusedMultiplyAdd(local.Y, scale, plane.Origin.Y),
            Math.FusedMultiplyAdd(local.Z, scale, plane.Origin.Z));

        private bool SameUv(Point2d a, Point2d b) => Math.Abs(a.X - b.X) <= UTolerance && Math.Abs(a.Y - b.Y) <= VTolerance;

        private void AddSegment(PlaneCell cell, Func<double, Point2d> read, bool coincident)
        {
            var first = read(0);
            var last = read(1);
            var start = FindNode(cell, first);
            var end = FindNode(cell, last);
            if (start == end && SameUv(first, read(.5)))
            {
                AddPoint(cell, first);
                return;
            }
            foreach (var index in _adjacent[start])
            {
                var edge = _edges[index];
                if (edge.Start != end && edge.End != end || !SameUv(read(.5), edge.Segment.Read(.5)))
                    continue;
                if (coincident && !edge.Segment.Coincident)
                    _edges[index] = edge with { Segment = edge.Segment with { Coincident = true } };
                return;
            }
            _adjacent[start].Add(_edges.Count);
            _adjacent[end].Add(_edges.Count);
            _edges.Add(new(start, end, new(cell, read, coincident)));
        }

        private void AddEdgeSegment(PlaneCell cell, Bounds2d bounds, bool varyingU, bool upper, bool coincident)
        {
            var fixedCoordinate = varyingU ? upper ? bounds.V.Max : bounds.V.Min : upper ? bounds.U.Max : bounds.U.Min;
            var key = (varyingU, fixedCoordinate);
            if (!_boundarySegments.TryGetValue(key, out var segments))
                _boundarySegments.Add(key, segments = []);
            var range = varyingU ? bounds.U : bounds.V;
            segments.Add(new(cell, range, coincident));
            FindNode(cell, varyingU ? new(range.Min, fixedCoordinate) : new(fixedCoordinate, range.Min));
            FindNode(cell, varyingU ? new(range.Max, fixedCoordinate) : new(fixedCoordinate, range.Max));
        }

        private int FindNode(PlaneCell cell, Point2d uv)
        {
            var point = Evaluate(cell, uv);
            for (var i = 0; i < _nodes.Count; i++)
                if (SameUv(_nodes[i].FirstParameters, uv) && point.OffsetFrom(_nodes[i].Point).Length <= tolerance / 32)
                    return i;
            _nodes.Add(new(point, uv, SurfaceIntersections.ProjectToPlane(plane, point)));
            _adjacent.Add([]);
            return _nodes.Count - 1;
        }

        private void AddPoint(PlaneCell cell, Point2d uv) => AddPoint(uv, Evaluate(cell, uv));

        private void AddPoint(Point2d uv, Point3d point)
        {
            var projected = SurfaceIntersections.ProjectToPlane(plane, point);
            var pc = clip.Clamp(projected);
            if (SurfaceIntersections.BoundPlaneLift(plane, pc, point) <= tolerance / 4 &&
                _points.All(sample => !SameUv(sample.FirstParameters, uv) ||
                    sample.Point.OffsetFrom(point).Length > tolerance / 32))
                _points.Add(new(point, uv, pc));
        }
    }
}
