// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/query/contact.rs::directed_penetration, signed_depth_at and point_trim_lower.

using static TedToolkit.Geometry.CertifiedGeometry;
using Interval = TedToolkit.Geometry.RoundedInterval;
using Piece = TedToolkit.Geometry.BSplineSurface.ContactPiece;

namespace TedToolkit.Geometry;

internal sealed partial class NativePreparedBrepContact
{
    private const int PointPieceLimit = 64;

    private static BrepPenetrationDepth SearchDepth(Brep first, Brep second, DepthFace[]? planesA, DepthFace[]? planesB,
        Point3d origin, double tolerance, double ceiling, double best, PenetrationWork work)
    {
        var a = new DepthSearchBody(first, origin, work);
        var b = new DepthSearchBody(second, origin, work);
        var normals = new List<Vector3d>();
        foreach (var face in a.Supports.Concat(b.Supports))
        {
            if (normals.Count == 64)
                break;
            work.Poll();
            if (face.Chart.Plane is { } plane &&
                plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
                AddAxis(normal);
        }
        AddAxis(new(1, 0, 0));
        AddAxis(new(0, 1, 0));
        AddAxis(new(0, 0, 1));

        var slabsA = a.Enclose(planesA, normals, work);
        var slabsB = b.Enclose(planesB, normals, work);
        for (var i = 0; i < normals.Count; i++)
        {
            var x = slabsA[i];
            var y = slabsB[i];
            var overlap = Math.BitIncrement(Math.Min(x.Max - y.Min, y.Max - x.Min));
            ceiling = Math.Min(ceiling, Math.Max(0, overlap));
            if (ceiling <= tolerance)
                return new(best, Math.Max(best, ceiling));
        }

        var cylinderA = ReadDepthCylinder(first, Math.Min(first.Tolerance, tolerance * .25), work);
        var cylinderB = ReadDepthCylinder(second, Math.Min(second.Tolerance, tolerance * .25), work);
        if (TrySeparateRadially(a, b, cylinderA, cylinderB, tolerance, work, out var radial))
            return new(0, radial);

        var ab = ScanBoundary(a, b, planesB, slabsB, cylinderB, tolerance, ceiling, best, work);
        var ba = ScanBoundary(b, a, planesA, slabsA, cylinderA, tolerance, ceiling, ab.LowerBound, work);
        return new(ba.LowerBound, Math.Max(ab.UpperBound, ba.UpperBound));

        void AddAxis(Vector3d axis)
        {
            if (!normals.Any(candidate => Math.Abs(candidate.Dot(axis)) > 1 - 1e-6))
                normals.Add(axis);
        }
    }

    private sealed class DepthSearchBody
    {
        internal Brep Body { get; }
        internal Point3d Origin { get; }
        internal DepthSupport[] Supports { get; }

        internal DepthSearchBody(Brep body, Point3d origin, PenetrationWork work)
        {
            Body = body;
            Origin = origin;
            Supports = new DepthSupport[body.Faces.Length];
            for (var i = 0; i < Supports.Length; i++)
            {
                work.Poll();
                var entity = body.Faces[i];
                var chart = new Face(body, new(i), entity);
                var covering = new List<Piece>();
                foreach (var piece in chart.NaturalSurface.ReadContactPieces(chart.Domain, origin, entity.Plane?.Origin, work.Poll))
                {
                    work.Poll();
                    covering.Add(piece);
                }
                if (covering.Count == 0)
                    throw new InvalidOperationException("A penetration face has no chart pieces in its modeled domain.");
                Supports[i] = new(chart, covering.ToArray());
            }
        }

        internal DepthSlab[] Enclose(DepthFace[]? planes, List<Vector3d> normals, PenetrationWork work)
        {
            if (planes is not null)
                return ReadSlabs(planes, Origin, normals, work);

            var slabs = new DepthSlab[normals.Count];
            for (var i = 0; i < normals.Count; i++)
            {
                var n = normals[i];
                var length = Root(Dot(n, n));
                var lo = double.PositiveInfinity;
                var hi = double.NegativeInfinity;
                foreach (var face in Supports)
                    foreach (var hull in face.Pieces)
                    {
                        work.Poll();
                        var bound = hull.ExtentAlong(n);
                        var projection = new Interval(bound.Min, bound.Max) / length;
                        lo = Math.Min(lo, projection.Low);
                        hi = Math.Max(hi, projection.High);
                    }
                slabs[i] = new(n, length, lo, hi, lo, hi);
            }
            return slabs;
        }
    }

    private sealed record DepthSupport(Face Chart, Piece[] Pieces);
    private readonly record struct DepthWorkItem(Face Chart, Piece Hull);

    private static BrepPenetrationDepth ScanBoundary(DepthSearchBody source, DepthSearchBody target, DepthFace[]? planes,
        DepthSlab[] slabs, DepthCylinder? enclosure, double tolerance, double ceiling, double best, PenetrationWork work)
    {
        var band = Math.Min(target.Body.Tolerance, tolerance * .25);
        var width = tolerance * .125;
        var core = planes is not null && ReadCore(target.Body, planes, slabs, target.Origin, tolerance, work);
        var pending = new PriorityQueue<DepthWorkItem, double>();
        foreach (var support in source.Supports)
        {
            var limit = Math.Min(ceiling, CylindricalDepth(support.Chart, enclosure, work));
            foreach (var piece in support.Pieces)
                Enqueue(support.Chart, piece, limit);
        }

        var tested = 0;
        while (pending.TryDequeue(out var item, out var priority))
        {
            work.Poll();
            var upper = -priority;
            if (Decided(upper) || tested >= PairLimit)
                return new(best, Math.Max(upper, Pruned()));
            tested++;
            var (face, piece) = item;
            if (face.ProvesOutside(piece))
                continue;

            var uv = piece.Midpoint;
            var point = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
            var local = point.OffsetFrom(source.Origin);
            var low = piece.Box.Min.OffsetFrom(local.AsPoint());
            var high = piece.Box.Max.OffsetFrom(local.AsPoint());
            var radius = Root(((Interval)Math.Max(Math.Abs(low.X), Math.Abs(high.X))).Square() +
                ((Interval)Math.Max(Math.Abs(low.Y), Math.Abs(high.Y))).Square() +
                ((Interval)Math.Max(Math.Abs(low.Z), Math.Abs(high.Z))).Square()).High;
            var reach = radius * (1 + Gamma(8)) + CoordinateAllowance(local.AsPoint(), source.Origin, Gamma(12));
            var depth = core && face.Plane is { } plane
                ? CoreDepth(plane, uv, target.Origin, slabs)
                : enclosure?.Core is { } axial
                    ? AxialSample(enclosure, axial, point, band, ref tested, work)
                    : SignedDepthAt(target, point, band, radius + tolerance, width * .5, tolerance, ref tested, work);
            var error = face.Plane is { } flat ? PlaneSampleError(flat, uv, point) : 0;
            if (depth.Lower > best && enclosure?.Core is not null && face.Plane is null)
                error = AxialSampleError(face.Surface, uv, point);
            var witness = Math.BitDecrement(depth.Lower - error);
            if (witness > best && face.ReadLocation(uv) == BrepFacePointLocation.Interior)
                best = witness;

            if (double.IsFinite(depth.Upper) && double.IsFinite(reach))
                upper = Math.Min(upper, depth.Upper + reach);
            if (!Decided(upper))
            {
                var middle = piece.Midpoint;
                if (!(piece.Domain.Min.X < middle.X && middle.X < piece.Domain.Max.X &&
                    piece.Domain.Min.Y < middle.Y && middle.Y < piece.Domain.Max.Y))
                    return new(best, Math.Max(Pruned(), Math.Max(upper, pending.TryPeek(out _, out var next) ? -next : 0)));
                foreach (var child in piece.Quarters())
                    Enqueue(face, child, upper);
            }
        }
        return new(best, Pruned());

        bool Decided(double upper) => upper <= tolerance || best > tolerance && upper <= best + width;
        double Pruned() => best > tolerance ? best + width : tolerance;

        void Enqueue(Face face, Piece piece, double upper)
        {
            work.Poll();
            foreach (var slab in slabs)
            {
                var (lo, hi) = piece.ExtentAlong(slab.Axis);
                var round = Gamma(12) * (Math.Abs(slab.Min) + Math.Abs(slab.Max) + Math.Abs(lo) + Math.Abs(hi));
                upper = Math.Min(upper, Math.Min(slab.Max - lo, Math.Min(hi - slab.Min, .5 * (slab.Max - slab.Min))) + round);
            }
            pending.Enqueue(new(face, piece), -Math.Max(0, upper));
        }
    }

    private static (double Lower, double Upper) CoreDepth(PlanarSurface3d plane, Point2d uv,
        Point3d origin, DepthSlab[] slabs)
    {
        var lower = double.PositiveInfinity;
        var upper = double.PositiveInfinity;
        foreach (var slab in slabs)
        {
            var depth = Project(plane, new(uv), origin, slab.Axis) / slab.Length;
            lower = Math.Min(lower, Math.Min((depth - slab.InnerMin).Low, ((Interval)slab.InnerMax - depth).Low));
            upper = Math.Min(upper, Math.Min((depth - slab.Min).High, ((Interval)slab.Max - depth).High));
        }
        return (lower > 0 ? lower : double.NegativeInfinity, upper);
    }

    private static double PlaneSampleError(PlanarSurface3d plane, Point2d uv, Point3d sample)
    {
        var errorX = Project(plane, new(uv), sample, new(1, 0, 0));
        var errorY = Project(plane, new(uv), sample, new(0, 1, 0));
        var errorZ = Project(plane, new(uv), sample, new(0, 0, 1));
        return Root(errorX.Square() + errorY.Square() + errorZ.Square()).High;
    }

    private static (double Lower, double Upper) SignedDepthAt(DepthSearchBody target, Point3d point, double band,
        double want, double width, double tolerance, ref int tested, PenetrationWork work)
    {
        work.Poll();
        var classification = target.Body.ClassifyPoint(point, true, band, band);
        work.Poll();
        bool? material = classification.Region is { } id ? !target.Body.GetRegion(id).IsVoid : null;
        if (!material.HasValue && classification.Boundary is null)
            return (double.NegativeInfinity, double.PositiveInfinity);
        var upper = double.PositiveInfinity;
        foreach (var face in target.Supports)
        {
            work.Poll();
            if (tested >= PairLimit)
                break;
            if (face.Chart.Plane is { } plane && PlaneFloor(plane, point) >= upper)
                continue;
            tested++;
            if (SupportWitness(face.Chart, point) is { } near)
                upper = Math.Min(upper, DistanceCeiling(point, near));
        }
        if (!material.HasValue)
            return (-upper, upper);

        var nearDepth = Math.Max(0, upper - width);
        if (material.Value && upper <= tolerance)
            return (0, upper);

        var targetDepth = material.Value ? Math.Max(nearDepth, Math.BitIncrement(tolerance)) : Math.Min(want, nearDepth);
        var lower = double.PositiveInfinity;
        foreach (var support in target.Supports)
        {
            work.Poll();
            if (tested >= PairLimit)
            {
                // An unchecked face can pass through the witness even when every
                // projection so far is far away. Preserve only the upper evidence.
                lower = 0;
                break;
            }
            tested++;
            var request = Math.Min(Math.Min(lower, targetDepth), double.MaxValue);
            lower = Math.Min(lower, PointTrimFloor(support.Chart, point, request, ref tested, work));
        }
        return material.Value ? (Math.Min(lower, upper), upper) : (double.NegativeInfinity, -lower);
    }

    // signed_depth_at calls closest_on with allow_edges=false. A projection
    // in the trim's tolerance zone can be past the boundary, and the stored
    // spatial edge may differ from the lifted trim. Require strict interior.
    private static Point3d? SupportWitness(Face face, Point3d point)
    {
        try
        {
            var natural = face.NaturalSurface.ActiveSurfaceBounds;
            Point2d uv;
            if (face.Plane is { } plane)
                uv = natural.Clamp(SurfaceIntersections.ProjectToPlane(plane, point));
            else if (face.NaturalSurface.TryDropPoint(point, out var drop, natural))
                uv = drop.Parameters;
            else
                return null;
            if (!face.Domain.Contains(uv) || face.ReadLocation(uv) != BrepFacePointLocation.Interior)
                return null;
            return face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static double PointTrimFloor(Face face, Point3d point, double want, ref int tested, PenetrationWork work)
    {
        work.Poll();
        if (face.Plane is { } plane)
        {
            var gap = PlaneFloor(plane, point);
            if (gap >= want)
                return gap;
        }
        var pending = new PriorityQueue<Piece, double>();
        foreach (var hull in face.NaturalSurface.ReadContactPieces(face.Domain, point, face.Plane?.Origin, work.Poll))
        {
            work.Poll();
            pending.Enqueue(hull, hull.DistanceFloor());
        }
        if (pending.Count == 0)
            return 0;

        // The least remaining patch floor bounds even an unfinished search.
        var local = 0;
        while (pending.TryDequeue(out var hull, out var lower))
        {
            work.Poll();
            if (lower >= want || local >= PointPieceLimit || tested >= PairLimit)
                return lower;
            local++;
            tested++;
            if (!face.ProvesOutside(hull))
                foreach (var child in hull.Quarters())
                    pending.Enqueue(child, child.DistanceFloor());
        }
        return double.PositiveInfinity;
    }

    private static double PlaneFloor(PlanarSurface3d plane, Point3d point)
    {
        var u = plane.AxisU;
        var v = plane.AxisV;
        var delta = point.OffsetFrom(plane.Origin);
        var n = u.Cross(v);
        var length = n.Length;
        var size = Math.BitIncrement(delta.MaximumMagnitude);
        var allowance = Gamma(2) * 2 * u.MaximumMagnitude * v.MaximumMagnitude * Math.Sqrt(3);
        if (!(length * (1 - Gamma(4)) - allowance > 0))
            return 0;
        var maxLength = Math.BitIncrement(length * (1 + Gamma(4)) + allowance);
        var error = Gamma(10) * 6 * size * u.MaximumMagnitude * v.MaximumMagnitude;
        var bound = Math.BitDecrement(Math.BitDecrement(Math.Abs(delta.Dot(n)) - error) / maxLength * (1 - Gamma(1)));
        return double.IsFinite(bound) ? Math.Max(0, bound) : 0;
    }

    private static double DistanceCeiling(Point3d point, Point3d candidate)
    {
        var offset = point.OffsetFrom(candidate);
        var distance = Math.Sqrt(offset.LengthSquared);
        // sqrt(DBL_MIN) marks the transition to subnormal squared norms.
        if (distance < 1.4916681462400413e-154 || !double.IsFinite(distance))
            distance = Root(((Interval)offset.X).Square() + ((Interval)offset.Y).Square() + ((Interval)offset.Z).Square()).High;
        var round = Gamma(8);
        return distance * (1 + round) + CoordinateAllowance(point, candidate, round);
    }

    private static double CoordinateAllowance(Point3d point, Point3d origin, double factor) =>
        factor * Math.Abs(point.X) + factor * Math.Abs(point.Y) + factor * Math.Abs(point.Z) +
        factor * Math.Abs(origin.X) + factor * Math.Abs(origin.Y) + factor * Math.Abs(origin.Z);
}
