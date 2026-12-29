// Adapts complete_sphere_outside and patch_beside in SolidCore's solidcore-step/src/assembly/seams.rs. See NOTICE.

using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const int OutsideSamples = 16;

    private static Dictionary<int, List<PreparedStepFace>> IndexClosedSurfaceEdgeUsers(IEnumerable<PreparedStepFace> faces)
    {
        var result = new Dictionary<int, List<PreparedStepFace>>();
        foreach (var face in faces)
        {
            if (face.Surface is not (SphereSurface3d or TorusSurface3d))
                continue;
            foreach (var edge in face.Bounds.Edges.SelectMany(loop => loop).Select(use => use.Edge).Distinct())
            {
                if (!result.TryGetValue(edge, out var uses))
                    result.Add(edge, uses = []);
                uses.Add(face);
            }
        }
        return result;
    }

    private static ISurface3d CompleteSphericalOutside(PreparedStepFace face, StepFaceTopology topology,
        Dictionary<int, List<PreparedStepFace>> users, double tolerance)
    {
        if (face.Surface is not SphereSurface3d sphere || face.Bounds.Vertices.Count != 0 ||
            face.Bounds.Edges is not [var rim] || rim.Length == 0)
            return face.Surface;
        if (IsSeamLoop(rim))
            return sphere;
        if (!HasNeighborOnSupport(face, users, support => support is SphereSurface3d neighbor &&
                Math.Abs(neighbor.Radius - sphere.Radius) <= tolerance &&
                neighbor.Frame.Origin.OffsetFrom(sphere.Frame.Origin).Length <= tolerance))
            return sphere;

        var origin = sphere.Frame.Origin;
        var north = origin.Along(sphere.Frame.ZAxis, sphere.Radius);
        var south = origin.Along(sphere.Frame.ZAxis, -sphere.Radius);
        var throughPole = false;
        for (var i = 0; i < rim.Length; i++)
        {
            var use = rim[i];
            var vertex = topology.Vertex(topology.StartVertex(use));
            var startPoint = Read(vertex.Point);
            var vertexReach = Math.Max(tolerance, vertex.Tolerance);
            if (startPoint.OffsetFrom(north).Length <= vertexReach || startPoint.OffsetFrom(south).Length <= vertexReach)
            {
                // A reversed use can be first in a cyclic STEP loop. Preserve the
                // authored meridian when the preceding use turns back at its pole.
                var before = rim[i == 0 ? rim.Length - 1 : i - 1];
                if (before.Edge == use.Edge && before.IsReversed != use.IsReversed)
                    return sphere;
                throughPole = true;
            }
            if (!throughPole)
            {
                var edge = topology.Modeled[use.Edge];
                var edgeReach = Math.Max(tolerance, topology.Edges[use.Edge].Tolerance);
                throughPole = FindPoleCrossing(edge, north, edgeReach) is not null ||
                    FindPoleCrossing(edge, south, edgeReach) is not null;
            }
        }

        var points = new Vector3d[rim.Length * OutsideSamples];
        var mean = default(Vector3d);
        var at = 0;
        foreach (var point in SampleOutsideLoop(rim, topology))
        {
            var direction = point.OffsetFrom(origin).Divide(sphere.Radius);
            points[at++] = direction;
            mean = mean.Add(direction);
        }
        var reach = tolerance / sphere.Radius;
        if (!throughPole && (!TryReadSphericalWinding(points, sphere.Frame, reach, out var originalTurn, out var twiceArea) ||
                Math.Abs(originalTurn) > Math.PI || !(twiceArea < 0)))
            return sphere;
        // At a pole longitude is arbitrary. Only the winding in the candidate
        // chart distinguishes the complement from the adjacent cap.
        if (!(mean.Length > points.Length * reach) || !mean.TryNormalizeDirection(out var pole))
            return sphere;

        // Place the north pole inside the patch. The same rim now winds toward the south cap.
        var start = Read(topology.Vertex(topology.StartVertex(rim[0])).Point).OffsetFrom(origin).Divide(sphere.Radius);
        var radial = start.Subtract(pole.Scale(start.Dot(pole)));
        if (radial.Length <= reach || !radial.TryNormalizeDirection(out var x) ||
            !Frame3d.TryCreate(origin, x, pole.Cross(x), out var frame) ||
            !TryReadSphericalWinding(points, frame, reach, out var turn, out _) || Math.Round(turn / Math.Tau) != -1)
            return sphere;
        return new SphereSurface3d(frame, sphere.Radius);
    }

    private static bool IsSeamLoop(FaceBoundaryUse[] loop) => loop.Length != 0 && loop.Length % 2 == 0 &&
        loop.GroupBy(use => use.Edge).All(uses => uses.Count() == 2 && uses.First().IsReversed != uses.Last().IsReversed);

    private static bool HasNeighborOnSupport(PreparedStepFace face, Dictionary<int, List<PreparedStepFace>> users,
        Func<ISurface3d, bool> matches) =>
        face.Bounds.Edges.SelectMany(loop => loop).Any(use => users.TryGetValue(use.Edge, out var adjacent) &&
            adjacent.Any(other => other.Id != face.Id && other.Reversed == face.Reversed && matches(other.Surface)));

    private static IEnumerable<Point3d> SampleOutsideLoop(FaceBoundaryUse[] loop, StepFaceTopology topology)
    {
        foreach (var use in loop)
        {
            var edge = topology.Modeled[use.Edge];
            var side = use.IsReversed ? SplineKnotSide.Left : SplineKnotSide.Right;
            for (var i = 0; i < OutsideSamples; i++)
            {
                var fraction = i / (double)OutsideSamples;
                var t = edge.Interval.Evaluate(use.IsReversed ? 1 - fraction : fraction);
                yield return edge.Curve.Evaluate(t, side);
            }
        }
    }

    private static bool TryReadSphericalWinding(Vector3d[] rim, Frame3d frame, double reach,
        out double angle, out double twiceArea)
    {
        angle = 0;
        twiceArea = 0;
        var start = default(Point2d);
        var before = default(Point2d);
        for (var i = 0; i <= rim.Length; i++)
        {
            var local = frame.ToLocal(rim[i % rim.Length]);
            var radial = double.Hypot(local.X, local.Y);
            if (!(radial > reach))
                return false;
            var raw = Math.Atan2(local.Y, local.X);
            var latitude = Math.Atan2(local.Z, radial);
            if (i == 0)
                start = before = new(raw, latitude);
            else
            {
                var next = new Point2d(before.X + AngleDifference(raw, before.X), latitude);
                twiceArea += (before.X - start.X) * (next.Y - start.Y) - (next.X - start.X) * (before.Y - start.Y);
                before = next;
            }
        }
        angle = before.X - start.X;
        return true;
    }
}
