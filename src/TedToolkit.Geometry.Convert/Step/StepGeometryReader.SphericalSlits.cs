// Adapts complete_slits, seated, and meridian_slit in solidcore-step/src/assembly/seams.rs. See NOTICE.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static PreparedStepFace CompleteSphericalSlit(PreparedStepFace face, StepFaceTopology topology, double tolerance)
    {
        if (face.Surface is not SphereSurface3d sphere || ReadSlitPath(face.Bounds) is not { } path)
            return face;

        if (FindSphereMeridian(sphere, path, topology, tolerance) is not { } radial)
        {
            if (SeatSphericalSlit(sphere, path, topology) is not { } seated ||
                FindSphereMeridian(seated, path, topology, tolerance) is not { } seatedRadial)
                throw new StepGeometryException(face.Id, "The slit does not lie on a meridian of the sphere.");
            (sphere, radial) = (seated, seatedRadial);
        }

        var first = topology.StartVertex(path[0]);
        var last = topology.StartVertex(path[^1] with { IsReversed = !path[^1].IsReversed });
        var startLatitude = Latitude(first);
        var endLatitude = Latitude(last);
        if (startLatitude == endLatitude)
            throw new StepGeometryException(face.Id, "The slit must have distinct meridian endpoints.");
        if (startLatitude > endLatitude)
        {
            path = [.. ReverseBoundaryUses(path)];
            (first, last) = (last, first);
            (startLatitude, endLatitude) = (endLatitude, startLatitude);
        }

        var frame = sphere.Frame;
        if (!Frame3d.TryCreate(frame.Origin, radial, frame.ZAxis, out var meridianFrame))
            throw new StepGeometryException(face.Id, "The slit has an indeterminate meridian frame.");
        var meridian = new Circle3d(meridianFrame, sphere.Radius);
        var extended = new List<FaceBoundaryUse>(path.Length + 2);
        if (startLatitude > -Math.PI / 2)
        {
            var south = topology.AddVertex(frame.Origin.Along(frame.ZAxis, -sphere.Radius));
            extended.Add(new(topology.AddCircularSeam(meridian, -Math.PI / 2, startLatitude, south, first), false));
            topology.SetVertexReach(first, meridian.Evaluate(startLatitude), tolerance);
        }
        extended.AddRange(path);
        if (endLatitude < Math.PI / 2)
        {
            var north = topology.AddVertex(frame.Origin.Along(frame.ZAxis, sphere.Radius));
            extended.Add(new(topology.AddCircularSeam(meridian, endLatitude, Math.PI / 2, last, north), false));
            topology.SetVertexReach(last, meridian.Evaluate(endLatitude), tolerance);
        }
        face.Bounds.Edges[0] = [.. extended, .. ReverseBoundaryUses(extended)];
        return face with { Surface = sphere };

        double Latitude(int vertexIndex)
        {
            var vertex = topology.Vertex(vertexIndex);
            var local = sphere.Frame.ToLocal(Read(vertex.Point));
            var r = double.Hypot(local.X, local.Y);
            var reach = Math.Max(tolerance, vertex.Tolerance);
            if (double.Hypot(r, Math.Abs(local.Z) - sphere.Radius) <= reach)
                return Math.CopySign(Math.PI / 2, local.Z);
            return Math.Atan2(local.Z, r);
        }
    }

    private static SphereSurface3d? SeatSphericalSlit(SphereSurface3d sphere, FaceBoundaryUse[] path, StepFaceTopology topology)
    {
        var origin = sphere.Frame.Origin;
        var first = Read(topology.Vertex(topology.StartVertex(path[0])).Point);
        var edge = topology.Modeled[path[path.Length / 2].Edge];
        var middle = edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(origin);
        if (!first.OffsetFrom(origin).TryNormalizeDirection(out var z) ||
            !middle.Subtract(z.Scale(middle.Dot(z))).TryNormalizeDirection(out var x) ||
            !Frame3d.TryCreate(origin, x, z.Cross(x), out var frame))
            return null;
        return new(frame, sphere.Radius);
    }

    private static Vector3d? FindSphereMeridian(SphereSurface3d sphere, FaceBoundaryUse[] path,
        StepFaceTopology topology, double tolerance)
    {
        var frame = sphere.Frame;
        Vector3d? radial = null;
        foreach (var use in path)
        {
            foreach (var point in SampleSlitEdge(topology.Modeled[use.Edge]))
            {
                var local = frame.ToLocal(point);
                var r = double.Hypot(local.X, local.Y);
                if (double.Hypot(r, Math.Abs(local.Z) - sphere.Radius) <= tolerance)
                    continue;
                if (radial is null)
                {
                    if (!(r > 0))
                        return null;
                    radial = frame.XAxis.Scale(local.X / r).Add(frame.YAxis.Scale(local.Y / r));
                }
                var (sin, cos) = Math.SinCos(Math.Atan2(local.Z, r));
                var expected = frame.Origin.Along(radial.Value, sphere.Radius * cos).Along(frame.ZAxis, sphere.Radius * sin);
                if (point.OffsetFrom(expected).Length > tolerance)
                    return null;
            }
        }
        return radial;
    }

    private sealed partial class StepFaceTopology
    {
        internal int AddCircularSeam(Circle3d circle, double first, double last, int start, int end)
        {
            var index = Edges.Count;
            AddEdge(BrepConverter.WithAnalyticEdgeForm(new EdgeRecord(BrepConverter.WriteCurve(circle),
                first, last, start, end, false, null)));
            return index;
        }
    }
}
