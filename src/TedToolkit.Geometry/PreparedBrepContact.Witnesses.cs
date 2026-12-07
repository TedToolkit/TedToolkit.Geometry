using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class PreparedBrepContact
{
    private static bool? FindMaterialContainment(Brep inner, Patch[] patches, Brep outer, double clearance)
    {
        var hasMaterial = false;
        foreach (var region in outer.Regions)
            hasMaterial |= !region.IsVoid;
        if (!hasMaterial)
            return false;

        var tolerance = Math.Min(1e-5, clearance / 8);
        var knownOutside = new bool[inner.Faces.Length];
        foreach (var patch in patches)
        {
            var face = patch.Face.Id.Index;
            if (knownOutside[face] || patch.Sample() is not { } point)
                continue;
            try
            {
                if (patch.Hull.PointEnclosureWidth(point.ParameterEnclosure, point.Point) >= clearance / 4)
                    continue;
                var classification = outer.ClassifyPoint(point.Point, includeBoundary: false, tolerance, tolerance);
                if (classification.Region is not { } region)
                    continue;
                if (!outer.GetRegion(region).IsVoid)
                    return true;
                knownOutside[face] = true;
            }
            catch (ArithmeticException)
            {
                // This sample cannot determine the side of the other boundary.
            }
        }
        return knownOutside.All(outside => outside) ? false : null;
    }

    private sealed partial class BracketSearch
    {
        private Vector3d ImproveWitness(Pair pair)
        {
            var a = pair.First;
            var b = pair.Second;
            var first = a.Sample();
            var second = b.Sample();
            if (first is null && second is null)
                return SupportConnector(a, b);
            for (var i = 0; i < WitnessProjections; i++)
            {
                var previousFirst = first;
                var previousSecond = second;
                if (first is { } p)
                    second = Project(b, p.Point, second);
                if (second is { } q)
                    first = Project(a, q.Point, first);
                if (first is { } at && second is { } bt)
                    Offer(pair, at, bt);
                if (first == previousFirst && second == previousSecond)
                    break;
            }
            return first is { } aPoint && second is { } bPoint ? bPoint.Point.OffsetFrom(aPoint.Point) : SupportConnector(a, b);
        }

        private static BoundarySample? Project(Patch patch, Point3d target, BoundarySample? current)
        {
            try
            {
                var uv = ProjectSupport(patch, target, current?.Parameters ?? patch.Domain.Midpoint);
                var candidate = uv is { } at && patch.Contains(at) ? patch.ReadSample(new(at)) :
                    patch.SampleBoundary(uv ?? patch.Domain.Midpoint);
                if (candidate is not { } next)
                    return current;
                return current is not { } old || next.Point.OffsetFrom(target).Length < old.Point.OffsetFrom(target).Length
                    ? next : current;
            }
            catch (ArithmeticException)
            {
                return current;
            }
        }

        private static Point2d? ProjectSupport(Patch patch, Point3d target, Point2d seed)
        {
            if (patch.Face.Plane is { } plane)
                return patch.Domain.Clamp(SurfaceIntersections.ProjectToPlane(plane, target));
            return patch.Face.Surface.TryDropPointFromSeed(target, patch.Domain, seed, out var drop, normalizeTangents: true)
                ? patch.Domain.Clamp(drop.Parameters) : null;
        }

        private static Vector3d SupportConnector(Patch first, Patch second)
        {
            try
            {
                // Untrimmed proposals are useful as directions for a lower bound.
                // Only Offer can accept a pair of points as an upper-bound witness.
                var a = first.Evaluate(first.Domain.Midpoint);
                var bUv = ProjectSupport(second, a.Point, second.Domain.Midpoint) ?? second.Domain.Midpoint;
                var b = second.Evaluate(bUv);
                if (ProjectSupport(first, b.Point, a.Parameters) is { } aUv)
                    a = first.Evaluate(aUv);
                return b.Point.OffsetFrom(a.Point);
            }
            catch (ArithmeticException)
            {
                return default;
            }
        }

        private void Offer(Pair pair, BoundarySample first, BoundarySample second)
        {
            if (!(first.Point.OffsetFrom(second.Point).Length < _upper))
                return;
            var p = pair.First.Hull.EnclosePoint(first.ParameterEnclosure, first.Point);
            var q = pair.Second.Hull.EnclosePoint(second.ParameterEnclosure, second.Point);
            var distance = BSplineSurface.ReadDistanceLength((p.X - q.X, p.Y - q.Y, p.Z - q.Z));
            var upper = (distance * (Interval)_scale).High;
            if (upper < _upper)
            {
                _upper = upper;
                _witness = new(first.Witness, second.Witness);
            }
        }
    }
}
