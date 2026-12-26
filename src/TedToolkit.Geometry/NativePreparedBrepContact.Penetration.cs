// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/contact.rs::penetration, directed_penetration, depth_extent_along and depth_slabs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class NativePreparedBrepContact
{
    internal sealed class PenetrationWork(int allowance, CancellationToken token)
    {
        private readonly int _limit = allowance;
        internal int Remaining { get; private set; } = allowance;
        internal CancellationToken Cancellation => token;

        internal void Poll()
        {
            token.ThrowIfCancellationRequested();
            if (Remaining == 0)
                throw new BrepPenetrationWorkLimitException(_limit);
            Remaining--;
        }
    }

    internal static BrepPenetrationDepth? Penetration(Brep first, Brep other, double tolerance, PenetrationWork work)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        work.Poll();
        if (!first.IsManifoldSolid || !other.IsManifoldSolid)
            throw new InvalidOperationException("Penetration requires two closed manifold solids.");
        if (HasUnsupportedDefinition(first, work) || HasUnsupportedDefinition(other, work))
            return null;
        if (AnalyticDepth(first, other, work) is { } answer)
            return answer;

        var a = SupportBounds(first, work);
        var b = SupportBounds(other, work);
        var origin = new Point3d(Shift(a.X, b.X), Shift(a.Y, b.Y), Shift(a.Z, b.Z));
        var left = ReadPlanes(first, work);
        var right = ReadPlanes(other, work);
        if (left is null || right is null)
        {
            // Any point inside a solid has clearance at most half its
            // narrowest enclosing width. Both hulls also limit the overlap.
            var upper = Math.Min(Ceiling(a.X, b.X), Math.Min(Ceiling(a.Y, b.Y), Ceiling(a.Z, b.Z)));
            return new(0, Math.Max(0, upper));
        }

        var axes = new List<Vector3d>();
        foreach (var face in left.Concat(right))
        {
            work.Poll();
            if (axes.Count == 64)
                break;
            if (face.Plane.AxisU.Cross(face.Plane.AxisV).TryNormalizeDirection(out var n) &&
                !axes.Any(axis => Math.Abs(axis.Dot(n)) > 1 - 1e-6))
                axes.Add(n);
        }
        foreach (var axis in new[] { new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1) })
            if (!axes.Any(n => Math.Abs(axis.Dot(n)) > 1 - 1e-6))
                axes.Add(axis);

        var slabsA = ReadSlabs(left, origin, axes, work);
        var slabsB = ReadSlabs(right, origin, axes, work);
        var ceiling = double.PositiveInfinity;
        for (var i = 0; i < axes.Count; i++)
        {
            var one = slabsA[i];
            var two = slabsB[i];
            var overlap = Math.Min(((Interval)one.Max - two.Min).High, ((Interval)two.Max - one.Min).High);
            ceiling = Math.Max(0, Math.Min(ceiling, overlap));
            if (ceiling <= tolerance)
                return new(0, ceiling);
        }
        var ab = DirectedDepth(left, other, right, slabsB, origin, tolerance, ceiling, 0, work);
        var ba = DirectedDepth(right, first, left, slabsA, origin, tolerance, ceiling, ab.LowerBound, work);
        return new(ba.LowerBound, Math.Max(ab.UpperBound, ba.UpperBound));

        static double Shift(ParameterInterval first, ParameterInterval second)
        {
            var lo = Math.Min(first.Min, second.Min);
            var hi = Math.Max(first.Max, second.Max);
            return lo > 0 && lo >= .5 * hi ? lo : hi < 0 && hi <= .5 * lo ? hi : 0;
        }

        static double Ceiling(ParameterInterval first, ParameterInterval second)
        {
            var overlap = Math.Min(((Interval)first.Max - second.Min).High, ((Interval)second.Max - first.Min).High);
            var width = Math.Max(((Interval)first.Max - first.Min).High, ((Interval)second.Max - second.Min).High);
            return Math.Min(overlap, Math.BitIncrement(.5 * width));
        }
    }

    // A general face's trims can differ from its edge records within the model zone.
    // Use every control of the positive-weight chart. Enclose the original affine
    // definition too, since the spline poles of a plane are rounded corner points.
    private static Bounds3d SupportBounds(Brep body, PenetrationWork work)
    {
        var bounds = Bounds3d.Empty;
        foreach (var face in body.Faces)
        {
            work.Poll();
            var controls = face.Surface.ControlPoints;
            for (var i = 0; i < controls.Length; i++)
            {
                if ((i & 255) == 0)
                    work.Poll();
                bounds = bounds.Include(controls[i]);
            }
            if (face.Plane is not { } plane || face.ModeledDomain is not { } domain)
                continue;
            var x = Project(plane, domain, default, new(1, 0, 0));
            var y = Project(plane, domain, default, new(0, 1, 0));
            var z = Project(plane, domain, default, new(0, 0, 1));
            bounds = bounds.Include(new(x.Low, y.Low, z.Low)).Include(new(x.High, y.High, z.High));
        }
        if (!bounds.Min.IsFinite || !bounds.Max.IsFinite)
            throw new ArithmeticException("The solid support enclosure exceeds available precision.");
        return bounds;
    }

    private static bool HasUnsupportedDefinition(Brep body, PenetrationWork work)
    {
        foreach (var face in body.Faces)
        {
            work.Poll();
            if (face.OffsetDefinition is not null || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.DraftedSurface is not null || face.ScrewSweepDefinition is not null)
                return true;
        }
        return false;
    }

    private sealed record DepthFace(PlanarSurface3d Plane, Bounds2d Domain, CertifiedFaceTrims Trims, bool Whole)
    {
        internal Interval Extent(Bounds2d box, Point3d origin, Vector3d axis) => Project(Plane, box, origin, axis);
    }

    // Evaluate the affine chart about the shared origin before projecting.
    // Interval subtraction encloses even an inexact translation.
    private static Interval Project(PlanarSurface3d plane, Bounds2d box, Point3d origin, Vector3d axis)
    {
        var p = plane.Origin;
        var baseValue = ((Interval)p.X - origin.X) * axis.X + ((Interval)p.Y - origin.Y) * axis.Y +
            ((Interval)p.Z - origin.Z) * axis.Z;
        return baseValue + new Interval(box.Min.X, box.Max.X) * Dot(plane.AxisU, axis) +
            new Interval(box.Min.Y, box.Max.Y) * Dot(plane.AxisV, axis);
    }

    private static DepthFace[]? ReadPlanes(Brep body, PenetrationWork work)
    {
        var faces = new DepthFace[body.Faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            work.Poll();
            var face = body.Faces[i];
            foreach (var loop in face.Loops)
            {
                var count = body.GetLoop(loop).TrimCount;
                for (var j = 0; j < count; j++)
                    work.Poll();
            }
            if (face.Plane is not { } plane || face.ModeledDomain is not { } domain ||
                CertifiedFaceTrims.TryCreate(body, face, cancellationToken: work.Cancellation) is not { } trims)
                return null;
            var rectangle = trims.CoversRectangle(domain);
            faces[i] = new(plane, domain, trims, rectangle);
        }
        return faces;
    }

    private readonly record struct DepthSlab(Vector3d Axis, Interval Length, double Min, double Max,
        double InnerMin, double InnerMax);

    private static DepthSlab[] ReadSlabs(DepthFace[] faces, Point3d origin, List<Vector3d> axes, PenetrationWork work)
    {
        var slabs = new DepthSlab[axes.Count];
        for (var i = 0; i < axes.Count; i++)
        {
            var n = axes[i];
            var length = Root(Dot(n, n));
            var span = faces[0].Extent(faces[0].Domain, origin, n) / length;
            foreach (var face in faces)
            {
                work.Poll();
                span = span.Hull(face.Extent(face.Domain, origin, n) / length);
            }
            slabs[i] = new(n, length, span.Low, span.High, span.Low, span.High);
        }
        return slabs;
    }

    // A void, recess or internal wall may cut through the outer support slabs.
    // Allow an inner material witness only if every face lies in a boundary strip
    // and a point in the resulting connected open core is classified as material.
    private static bool ReadCore(Brep target, DepthFace[] faces, DepthSlab[] slabs, Point3d origin,
        double tolerance, PenetrationWork work)
    {
        if (faces.Length > 16)
            return false;
        foreach (var face in faces)
        {
            work.Poll();
            var covered = false;
            for (var i = 0; i < slabs.Length; i++)
            {
                work.Poll();
                var slab = slabs[i];
                var span = face.Extent(face.Domain, origin, slab.Axis) / slab.Length;
                if (span.High <= slab.Min + tolerance / 32)
                    slabs[i] = slab with { InnerMin = Math.Max(slab.InnerMin, span.High) };
                else if (span.Low >= slab.Max - tolerance / 32)
                    slabs[i] = slab with { InnerMax = Math.Min(slab.InnerMax, span.Low) };
                else
                    continue;
                covered = true;
                break;
            }
            if (!covered)
                return false;
        }

        var point = SupportBounds(target, work).Midpoint;
        var band = Math.Min(target.Tolerance, tolerance * .25);
        foreach (var slab in slabs)
        {
            var n = slab.Axis;
            var projection = (((Interval)point.X - origin.X) * n.X + ((Interval)point.Y - origin.Y) * n.Y +
                ((Interval)point.Z - origin.Z) * n.Z) / slab.Length;
            if (projection.Low <= slab.InnerMin + band || projection.High >= slab.InnerMax - band)
                return false;
        }
        work.Poll();
        var classification = target.ClassifyPoint(point, true, band, band);
        work.Poll();
        return classification.Region is { } region && !target.GetRegion(region).IsVoid;
    }

    private static Interval Dot(Vector3d a, Vector3d b) =>
        (Interval)a.X * b.X + (Interval)a.Y * b.Y + (Interval)a.Z * b.Z;

    private static BrepPenetrationDepth DirectedDepth(DepthFace[] source, Brep target, DepthFace[] faces,
        DepthSlab[] slabs, Point3d origin, double tolerance, double ceiling, double best, PenetrationWork work)
    {
        var inside = ReadCore(target, faces, slabs, origin, tolerance, work);
        var pending = new PriorityQueue<(DepthFace Face, Bounds2d Domain), double>();
        foreach (var face in source)
            Queue(face, face.Domain, ceiling);

        var tested = 0;
        while (pending.TryDequeue(out var item, out var negative))
        {
            work.Poll();
            var upper = -negative;
            if (new BrepPenetrationDepth(best, Math.Max(best, upper)).IsResolved(tolerance) || tested++ >= PairLimit)
                return new(best, Math.Max(best, upper));
            if (!inside)
                return new(best, Math.Max(best, upper));
            var (face, domain) = item;
            var middle = domain.Midpoint;
            if (face.Whole || face.Trims.Classify(new(middle)) == true)
            {
                var lower = double.PositiveInfinity;
                foreach (var slab in slabs)
                {
                    work.Poll();
                    var projection = face.Extent(new(middle), origin, slab.Axis) / slab.Length;
                    lower = Math.Min(lower, Math.Min((projection - slab.InnerMin).Low, ((Interval)slab.InnerMax - projection).Low));
                }
                best = Math.Max(best, lower);
            }
            // The extracted item has the greatest outstanding ceiling, in either child order.
            if (new BrepPenetrationDepth(best, Math.Max(best, upper)).IsResolved(tolerance))
                return new(best, Math.Max(best, upper));
            if (!(domain.Min.X < middle.X && middle.X < domain.Max.X && domain.Min.Y < middle.Y && middle.Y < domain.Max.Y))
                return new(best, Math.Max(best, upper));
            Queue(face, new(domain.Min, middle), upper);
            Queue(face, new(middle.X, domain.Min.Y, domain.Max.X, middle.Y), upper);
            Queue(face, new(domain.Min.X, middle.Y, middle.X, domain.Max.Y), upper);
            Queue(face, new(middle, domain.Max), upper);
        }
        return new(best, best);

        void Queue(DepthFace face, Bounds2d rectangle, double upper)
        {
            work.Poll();
            if (!face.Whole && face.Trims.Classify(rectangle) == false)
                return;
            foreach (var slab in slabs)
            {
                work.Poll();
                var span = face.Extent(rectangle, origin, slab.Axis) / slab.Length;
                // An interior ball cannot pass through either supporting plane.
                upper = Math.Min(upper, Math.Min(((Interval)slab.Max - span.Low).High,
                    Math.Min((span.High - (Interval)slab.Min).High, (((Interval)slab.Max - slab.Min) * .5).High)));
            }
            pending.Enqueue((face, rectangle), -Math.Max(0, upper));
        }
    }
}
