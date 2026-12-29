// Adapts settle_lunes, lune_confirmed and plane_settled in solidcore-step/src/assembly/seams.rs. See NOTICE.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    // At each pole the angular parameter is free. A wide sector and a narrow
    // sector with a mistaken winding have the same two spatial meridians.
    private static HashSet<int> ConfirmSectorSides(PreparedStepFace[] shell, StepFaceTopology topology,
        double tolerance, bool cavity)
    {
        var confirmed = new HashSet<int>();
        if (!shell.Any(face => face.Surface is PlacedRevolutionSurface3d))
            return confirmed;

        var bounds = shell.Select(face => topology.ExpandEdgeUses(face.Bounds)).ToArray();
        var incident = new Dictionary<int, List<(int Face, bool Reversed)>>();
        var settled = new Dictionary<int, bool>();
        for (var i = 0; i < shell.Length; i++)
        {
            foreach (var use in bounds[i].Edges.SelectMany(loop => loop))
            {
                if (!incident.TryGetValue(use.Edge, out var users))
                    incident.Add(use.Edge, users = []);
                users.Add((i, use.IsReversed));
            }
        }

        for (var i = 0; i < shell.Length; i++)
        {
            if (shell[i] is not { Surface: PlacedRevolutionSurface3d { ProfilePeriod: null, ProfileParameterFirst: false } support,
                    Seam: null } || support.Placement != Transform3d.Identity || !double.IsFinite(support.ProfileDomain.Length) ||
                !support.AxisDirection.TryNormalizeDirection(out var axis))
                continue;

            try
            {
                var low = support.Evaluate(0, support.ProfileDomain.Min);
                var high = support.Evaluate(0, support.ProfileDomain.Max);
                if (low.OffsetFrom(high).Length <= tolerance || !OnAxis(low) || !OnAxis(high))
                    continue;
                var meridians = bounds[i].Edges.LastOrDefault(loop => CrossesBothPoles(loop, low, high));
                if (meridians is not null && Agrees(i, support, meridians, low, high, axis))
                    confirmed.Add(i);
            }
            catch (Exception error) when (IsImportFailure(error))
            {
                // The neighboring faces supply optional evidence. The usual
                // angular fit still handles an unprojectable boundary.
                continue;
            }

            bool OnAxis(Point3d point)
            {
                var offset = point.OffsetFrom(support.AxisOrigin);
                return offset.Cross(axis).Length <= 1e-9 * (1 + offset.Length);
            }
        }
        return confirmed;

        bool CrossesBothPoles(FaceBoundaryUse[] loop, Point3d low, Point3d high)
        {
            if (loop.Length < 2 || loop.DistinctBy(use => use.Edge).Count() < loop.Length)
                return false;
            var south = false;
            var north = false;
            foreach (var use in loop)
            {
                var vertex = topology.Vertex(topology.StartVertex(use));
                var start = Read(vertex.Point);
                var reach = Math.Max(tolerance, vertex.Tolerance);
                south |= start.OffsetFrom(low).Length <= reach;
                north |= start.OffsetFrom(high).Length <= reach;
            }
            return south && north;
        }

        bool Agrees(int index, PlacedRevolutionSurface3d support, FaceBoundaryUse[] meridians,
            Point3d low, Point3d high, Vector3d axis)
        {
            var wall = shell[index];
            var byPlane = new SortedDictionary<int, List<FaceBoundaryUse>>();
            var agreed = false;
            foreach (var edge in meridians)
            {
                foreach (var (other, reversed) in incident[edge.Edge])
                {
                    var neighbor = shell[other];
                    var flat = neighbor.Surface is PlanarSurface3d;
                    if (index == other || !flat && !SharesSectorSupport(wall, neighbor))
                        continue;
                    var reverseWall = edge.IsReversed ^ wall.Reversed ^ wall.ShellFlip;
                    if (reverseWall == (reversed ^ neighbor.Reversed ^ neighbor.ShellFlip) ||
                        !flat && wall.Reversed != neighbor.Reversed)
                        return false;
                    if (!flat)
                    {
                        agreed = true;
                        continue;
                    }
                    if (!byPlane.TryGetValue(other, out var shared))
                        byPlane.Add(other, shared = []);
                    shared.Add(new(edge.Edge, reversed));
                }
            }

            if (byPlane.Count == 0)
                return agreed;
            var projector = new SurfaceProjector(support);
            foreach (var (other, shared) in byPlane)
            {
                var plane = (PlanarSurface3d)shell[other].Surface;
                if (!settled.TryGetValue(other, out var trusted))
                    settled.Add(other, trusted = PlaneWindingAgrees(plane, bounds[other], topology, tolerance));
                if (!trusted || !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
                    return false;
                var through = Math.Abs(normal.Dot(high.OffsetFrom(low))) <= tolerance;
                var radialSum = 0d;
                var largest = -1d;
                var along = 0d;
                foreach (var use in shared)
                {
                    const int samples = 16;
                    var edge = topology.Modeled[use.Edge];
                    var reach = Math.Max(tolerance, topology.Edges[use.Edge].Tolerance);
                    Point3d At(int k) => edge.Curve.Evaluate(edge.Interval.Evaluate((use.IsReversed ? samples - k : k) / (double)samples));
                    var first = At(0);
                    var point = At(1);
                    for (var k = 2; k <= samples; k++)
                    {
                        var last = At(k);
                        var offset = point.OffsetFrom(low);
                        var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
                        var radius = radial.Length;
                        through &= Math.Abs(offset.Dot(normal)) <= reach;
                        var inside = normal.Cross(last.OffsetFrom(first));
                        if (radius > tolerance)
                            radialSum += inside.Dot(radial) / radius;
                        if (radius > largest && projector.TryProject(point, out var sample))
                        {
                            var (_, du, dv) = support.EvaluateWithDerivatives(sample.Parameters.X, sample.Parameters.Y);
                            largest = radius;
                            along = du.Cross(dv).Dot(inside) * (wall.Reversed ^ wall.ShellFlip ? -1 : 1);
                        }
                        first = point;
                        point = last;
                    }
                }
                if (!through)
                    continue;
                // A void shell may face either way. Only on the material shell
                // can a flat lying inside the rim refute an inward-facing side.
                if (largest < 0 || !cavity && radialSum < 0 && along > 0)
                    return false;
                agreed = true;
            }
            return agreed;
        }
    }

    // Equal supports can have distinct STEP entity numbers. Evaluate the
    // stored chart itself, since a reparameterization can reverse its normal.
    private static bool SharesSectorSupport(PreparedStepFace first, PreparedStepFace second)
    {
        if (second.Surface is not PlacedRevolutionSurface3d b ||
            first.Surface is not PlacedRevolutionSurface3d a ||
            a.ProfileParameterFirst != b.ProfileParameterFirst || a.Placement != b.Placement ||
            a.AxisOrigin != b.AxisOrigin || a.AxisDirection != b.AxisDirection)
            return false;
        if (ReferenceEquals(a.Profile, b.Profile))
            return true;
        return a.Profile is BSplineCurve x && b.Profile is BSplineCurve y &&
            x.Degree == y.Degree && x.Knots.SequenceEqual(y.Knots) &&
            x.ControlPoints.SequenceEqual(y.ControlPoints) && x.Weights.SequenceEqual(y.Weights);
    }

    private static bool PlaneWindingAgrees(PlanarSurface3d plane, StepFaceBounds bounds,
        StepFaceTopology topology, double tolerance)
    {
        var uses = ToParameterUses(bounds.Edges);
        if (!SurfaceBoundaryExtent.TryMeasure(plane, SpatialFaceUses(uses, topology), tolerance, out var domain))
            return false;
        var outerArea = 0d;
        foreach (var path in uses)
        {
            if (!BrepConverter.TryRecoverExactParameterLoop(plane, topology.Edges, path, out var loop, tolerance, domain) ||
                ReadLoopArea(loop, domain.Size) is not { } area)
                return false;
            if (Math.Abs(area) > Math.Abs(outerArea))
                outerArea = area;
        }
        return outerArea > 0;
    }
}
