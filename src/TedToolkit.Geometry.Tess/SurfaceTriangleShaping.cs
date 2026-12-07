// Adapts Lawson flips and circumcentre insertion in SolidCore's mesher/shape.rs. See NOTICE.

using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tess;

internal sealed class SurfaceTriangleShaping(PlanarTriangulation mesh, List<Point2d> sites, List<Point3d> positions,
    SurfaceProjector projector, Func<Point2d, Point2d> toParameters, Func<Point2d, Point2d> toMetric,
    Func<Point2d, Point3d> evaluate, Action<Side, double>? requestSplit, BrepTessellationOptions options,
    int face, double maximumLength, int boundaryCount, PoleCapLayout? caps)
{
    private const double LongSideFactor = 1.5;
    private const double CrowdFraction = .25;
    private const int FlipsPerTriangle = 8;
    private const int FlipsPerPoint = 256;
    private readonly double _minimumAngle = options.MinimumTriangleAngleRadians!.Value;
    private readonly double _chordTolerance = options.ChordTolerance;

    internal BrepFaceShapingLimit? Run(int[] interior)
    {
        var pending = new Queue<int>();
        var queued = new HashSet<int>();
        var stalled = new Dictionary<int, FaceShapingLimitReason>();
        var initialSides = interior.SelectMany(index => Sides(mesh.GetTriangle(index))).Distinct()
            .OrderBy(side => side.A).ThenBy(side => side.B);
        Flip(initialSides, (int)Math.Min(int.MaxValue, (long)FlipsPerTriangle * interior.Length));
        foreach (var index in interior.Order())
            Enqueue(index);

        var budgetExhausted = false;
        while (pending.TryDequeue(out var index))
        {
            queued.Remove(index);
            var triangle = mesh.GetTriangle(index);
            if (Inspect(triangle) is not { NeedsRefinement: true } quality)
                continue;
            if (quality.IsAcute && !quality.IsLong && !quality.Sags && IsFixedCorner(triangle, quality.SharpestVertex))
            {
                stalled[index] = FaceShapingLimitReason.BoundaryCorner;
                continue;
            }
            if (positions.Count - boundaryCount >= options.MaximumInteriorPointsPerFace)
            {
                budgetExhausted = true;
                break;
            }

            var reason = Refine(index, triangle, quality.Longest);
            if (reason != FaceShapingLimitReason.None)
                stalled[index] = reason;
        }

        var limit = budgetExhausted ? FaceShapingLimitReason.PointBudget : FaceShapingLimitReason.None;
        var smallest = Math.PI;
        foreach (var index in mesh.Interior() ?? throw new InvalidOperationException("Shaping changed the chart region."))
        {
            if (Inspect(mesh.GetTriangle(index)) is not { } quality)
                continue;
            smallest = Math.Min(smallest, quality.MinimumAngle);
            if (quality.NeedsRefinement && stalled.TryGetValue(index, out var reason))
                limit |= reason;
        }
        return limit == FaceShapingLimitReason.None ? null : new(face, smallest, limit);

        FaceShapingLimitReason Refine(int index, ChartTriangle triangle, double longest)
        {
            if (!TriangleShapeGeometry.TryCircumcenter(positions[triangle.A], positions[triangle.B], positions[triangle.C],
                    _chordTolerance, out var center, out var radius, out var weightB, out var weightC))
                return FaceShapingLimitReason.TriangleFloor;
            var a = toParameters(sites[triangle.A]);
            var b = toParameters(sites[triangle.B]);
            var c = toParameters(sites[triangle.C]);
            var hint = new Point2d(a.X + weightB * (b.X - a.X) + weightC * (c.X - a.X),
                a.Y + weightB * (b.Y - a.Y) + weightC * (c.Y - a.Y));
            if (!double.IsFinite(hint.X) || !double.IsFinite(hint.Y) ||
                !projector.TryProject(center, out var projection, radius + _chordTolerance, hint))
                return FaceShapingLimitReason.ParameterResolution;

            // The projector returns a canonical UV. Walk in the triangle's branch across a periodic seam.
            var metric = toMetric(projector.LiftParametersNear(projection.Parameters, hint));
            var site = InspectSite(metric, index);
            if (caps is not null && site.Encroached.Count > 0 && site.Encroached.Keys.All(caps.RingSides.ContainsKey))
            {
                var first = site.Encroached.OrderBy(entry => entry.Key.A).ThenBy(entry => entry.Key.B).First();
                if (caps.TryHalve(mesh, sites, positions, first.Key, first.Value, evaluate, _minimumAngle, CrowdFraction * longest)
                    is { } divided)
                {
                    UpdateShape(divided);
                    Enqueue(index);
                    return FaceShapingLimitReason.None;
                }
                if (OffCenter(first.Key, first.Value) is { } shifted)
                {
                    var alternative = InspectSite(shifted, first.Value);
                    if (alternative.Location.IsInside && alternative.Encroached.Count == 0)
                    {
                        metric = shifted;
                        site = alternative;
                    }
                }
            }
            if (site.Encroached.Count > 0)
                return RequestBoundary(triangle, longest, site.Encroached.Keys);
            if (!site.Location.IsInside)
                return FaceShapingLimitReason.ParameterResolution;
            foreach (var near in site.Nearby)
            {
                var candidate = mesh.GetTriangle(near);
                for (var i = 0; i < 3; i++)
                    if (site.Position.OffsetFrom(positions[candidate.GetVertex(i)]).Length < CrowdFraction * longest)
                        return FaceShapingLimitReason.Crowded;
            }

            if (mesh.InsertForShaping(metric, site.Location) is not { } insertion)
                return FaceShapingLimitReason.ParameterResolution;
            positions.Add(site.Position);
            UpdateShape(insertion);
            return FaceShapingLimitReason.None;
        }

        void UpdateShape(Insertion insertion)
        {
            foreach (var changed in insertion.ChangedTriangles)
                Enqueue(changed);
            Flip(insertion.OppositeSides, FlipsPerPoint);
        }

        void Flip(IEnumerable<Side> sides, int budget)
        {
            var edges = new Stack<Side>(sides);
            while (budget > 0 && edges.TryPop(out var side))
            {
                if (!mesh.TryFlipInSpace(side, positions, out var changed))
                    continue;
                budget--;
                Enqueue(changed.First);
                Enqueue(changed.Second);
                foreach (var next in Sides(mesh.GetTriangle(changed.First)))
                    edges.Push(next);
                foreach (var next in Sides(mesh.GetTriangle(changed.Second)))
                    edges.Push(next);
            }
        }

        void Enqueue(int index)
        {
            stalled.Remove(index);
            if (queued.Add(index))
                pending.Enqueue(index);
        }
    }

    private SiteCandidate InspectSite(Point2d metric, int hint)
    {
        var location = mesh.LocateForShaping(metric, hint);
        var encroached = new Dictionary<Side, int>();
        if (!location.IsInside || location.Side is { } on && mesh.AcrossInterior(on, location.Triangle) < 0)
        {
            if (location.Side is { } boundary)
                encroached.Add(boundary, location.Triangle);
            return new(location, default, [], encroached);
        }

        var point = evaluate(metric);
        var nearby = new List<int>(4) { location.Triangle };
        foreach (var side in Sides(mesh.GetTriangle(location.Triangle)))
        {
            var neighbor = mesh.AcrossInterior(side, location.Triangle);
            if (neighbor >= 0)
                nearby.Add(neighbor);
        }
        foreach (var index in nearby)
            foreach (var side in Sides(mesh.GetTriangle(index)))
                if (mesh.IsConstraint(side) && Encroaches(point, side))
                    encroached.TryAdd(side, index);
        return new(location, point, nearby, encroached);
    }

    private Point2d? OffCenter(Side side, int triangle)
    {
        var opposite = mesh.GetTriangle(triangle).Opposite(side);
        var a = positions[side.A];
        var b = positions[side.B];
        var midpoint = a.Midpoint(b);
        var sideVector = b.OffsetFrom(a);
        if (!sideVector.TryNormalizeDirection(out var along))
            return null;
        var fromMidpoint = positions[opposite].OffsetFrom(midpoint);
        var across = fromMidpoint.Subtract(along.Scale(fromMidpoint.Dot(along)));
        if (!across.TryNormalizeDirection(out var direction))
            return null;
        var height = .5 * sideVector.Length * Math.Tan(_minimumAngle * 1.001);
        var target = midpoint.Along(direction, height);
        if (!target.IsFinite)
            return null;
        var qa = sites[side.A];
        var qb = sites[side.B];
        var qc = sites[opposite];
        var factor = height / across.Length;
        var hint = toParameters(new(double.Lerp(double.Lerp(qa.X, qb.X, .5), qc.X, factor),
            double.Lerp(double.Lerp(qa.Y, qb.Y, .5), qc.Y, factor)));
        if (!double.IsFinite(hint.X) || !double.IsFinite(hint.Y) ||
            !projector.TryProject(target, out var projection, height + _chordTolerance, hint))
            return null;
        return toMetric(projector.LiftParametersNear(projection.Parameters, hint));
    }

    private Quality? Inspect(ChartTriangle triangle)
    {
        var a = positions[triangle.A];
        var b = positions[triangle.B];
        var c = positions[triangle.C];
        if (a == b || b == c || c == a)
            return null;
        var first = TriangleShapeGeometry.Angle(a, b, c);
        var second = TriangleShapeGeometry.Angle(b, c, a);
        var third = TriangleShapeGeometry.Angle(c, a, b);
        var sharpest = first <= second && first <= third ? 0 : second <= third ? 1 : 2;
        var smallest = Math.Min(first, Math.Min(second, third));
        var ab = a.OffsetFrom(b).Length;
        var bc = b.OffsetFrom(c).Length;
        var ca = c.OffsetFrom(a).Length;
        var longest = Math.Max(ab, Math.Max(bc, ca));
        var field = options.MaximumEdgeLengthAt;
        var tooLong = field is null ? longest / maximumLength > LongSideFactor
            : Exceeds(ab, a, b) || Exceeds(bc, b, c) || Exceeds(ca, c, a);
        var center = new Point2d(sites[triangle.A].X / 3 + sites[triangle.B].X / 3 + sites[triangle.C].X / 3,
            sites[triangle.A].Y / 3 + sites[triangle.B].Y / 3 + sites[triangle.C].Y / 3);
        var centroid = a.Along(b.OffsetFrom(a).Divide(3).Add(c.OffsetFrom(a).Divide(3)), 1);
        var sags = evaluate(center).OffsetFrom(centroid).Length > _chordTolerance;
        if (!sags)
            foreach (var side in Sides(triangle))
            {
                if (mesh.IsConstraint(side))
                    continue;
                var from = sites[side.A];
                var to = sites[side.B];
                var middle = new Point2d(double.Lerp(from.X, to.X, .5), double.Lerp(from.Y, to.Y, .5));
                if (evaluate(middle).OffsetFrom(positions[side.A].Midpoint(positions[side.B])).Length <= _chordTolerance)
                    continue;
                sags = true;
                break;
            }
        return new(smallest, sharpest, longest, smallest + 1e-12 < _minimumAngle, tooLong, sags);

        bool Exceeds(double length, Point3d from, Point3d to) =>
            length / SurfaceMeshSizing.Local(maximumLength, field, from.Midpoint(to)) > LongSideFactor;
    }

    private bool IsFixedCorner(ChartTriangle triangle, int vertex) =>
        mesh.IsConstraint(triangle.GetSide(vertex)) && mesh.IsConstraint(triangle.GetSide((vertex + 2) % 3));

    private bool Encroaches(Point3d point, Side side)
    {
        var first = positions[side.A];
        var last = positions[side.B];
        return caps?.RingSides.ContainsKey(side) == true
            ? TriangleShapeGeometry.Angle(point, first, last) > Math.PI - 2 * _minimumAngle
            : point.OffsetFrom(first.Midpoint(last)).Length < .5 * first.OffsetFrom(last).Length;
    }

    private FaceShapingLimitReason RequestBoundary(ChartTriangle triangle, double longest, IEnumerable<Side> sides)
    {
        if (triangle.A < boundaryCount && triangle.B < boundaryCount && triangle.C < boundaryCount &&
            Sides(triangle).Count(mesh.IsConstraint) <= 1 && longest > 0)
        {
            var a = positions[triangle.A];
            var ab = positions[triangle.B].OffsetFrom(a).Divide(longest);
            var ac = positions[triangle.C].OffsetFrom(a).Divide(longest);
            if (ab.Cross(ac).Length < _chordTolerance / longest)
                return FaceShapingLimitReason.NarrowRegion;
        }
        var reason = FaceShapingLimitReason.None;
        foreach (var side in sides)
        {
            if (caps?.RingSides.ContainsKey(side) == true)
                reason |= FaceShapingLimitReason.PoleRing;
            else
            {
                reason |= FaceShapingLimitReason.SharedBoundary;
                if (mesh.IsConstraint(side))
                    requestSplit?.Invoke(side, .5);
            }
        }
        return reason;
    }

    private static IEnumerable<Side> Sides(ChartTriangle triangle)
    {
        yield return triangle.GetSide(0);
        yield return triangle.GetSide(1);
        yield return triangle.GetSide(2);
    }

    private readonly record struct Quality(double MinimumAngle, int SharpestVertex, double Longest,
        bool IsAcute, bool IsLong, bool Sags)
    {
        internal bool NeedsRefinement => IsAcute || IsLong || Sags;
    }

    private readonly record struct SiteCandidate(ChartLocation Location, Point3d Position, List<int> Nearby,
        Dictionary<Side, int> Encroached);
}
