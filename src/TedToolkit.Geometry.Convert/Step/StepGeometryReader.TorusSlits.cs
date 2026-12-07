// Adapts complete_slits and torus_slit in solidcore-step/src/assembly/seams.rs. See NOTICE.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static PreparedStepFace CompleteTorusSlit(PreparedStepFace face, StepFaceTopology topology, double tolerance)
    {
        if (face.Surface is not TorusSurface3d torus || ReadSlitPath(face.Bounds) is not { } path)
            return face;

        var start = topology.StartVertex(path[0]);
        var lastUse = path[^1];
        var end = topology.StartVertex(lastUse with { IsReversed = !lastUse.IsReversed });
        var firstPoint = Read(topology.Vertex(start).Point);
        var endPoint = Read(topology.Vertex(end).Point);
        var frame = torus.Frame;
        var local = frame.ToLocal(firstPoint);
        var distance = double.Hypot(local.X, local.Y);
        if (!(distance > 0))
            throw new StepGeometryException(face.Id, "The torus slit starts on its axis.");
        var radial = frame.XAxis.Scale(local.X / distance).Add(frame.YAxis.Scale(local.Y / distance));
        var tube = (Center: frame.Origin.Along(radial, torus.MajorRadius), Normal: radial.Cross(frame.ZAxis));
        var ring = (Center: frame.Origin.Along(frame.ZAxis, local.Z), Normal: frame.ZAxis);
        var windsTube = FollowsCircle(tube, path, firstPoint, topology, tolerance);
        if (!windsTube && !FollowsCircle(ring, path, firstPoint, topology, tolerance))
            throw new StepGeometryException(face.Id, "The slit does not lie on a ring or tube circle of the torus.");

        var (circle, other) = windsTube ? (tube, ring) : (ring, tube);
        var round = new List<FaceBoundaryUse>(path);
        var lastEdge = topology.Modeled[lastUse.Edge];
        var before = lastEdge.Curve.Evaluate(lastEdge.Interval.Evaluate(lastUse.IsReversed
            ? 1d / SlitSamples : 1d - 1d / SlitSamples));
        var endRadial = endPoint.OffsetFrom(circle.Center);
        var radius = endRadial.Length;
        if (!endRadial.TryNormalizeDirection(out var x))
            throw new StepGeometryException(face.Id, "The torus slit ends at the center of its seam circle.");
        var y = circle.Normal.Cross(x);
        var increasing = endPoint.OffsetFrom(before).Dot(y) >= 0;
        if (start != end)
        {
            if (!increasing)
                y = y.Scale(-1);
            var target = firstPoint.OffsetFrom(circle.Center);
            var sweep = PeriodicParameterMath.PositiveRemainder(Math.Atan2(target.Dot(y), target.Dot(x)), Math.Tau);
            if (!(sweep * radius > tolerance) || !Frame3d.TryCreate(circle.Center, x, y, out var extensionFrame))
                throw new StepGeometryException(face.Id, "The torus slit has no usable arc back to its start.");
            round.Add(new(topology.AddCircularSeam(new(extensionFrame, radius), 0, sweep, end, start), false));
        }

        var otherRadial = firstPoint.OffsetFrom(other.Center);
        if (!otherRadial.TryNormalizeDirection(out var otherX) ||
            !Frame3d.TryCreate(other.Center, otherX, other.Normal.Cross(otherX), out var otherFrame))
            throw new StepGeometryException(face.Id, "The second torus seam has an indeterminate circle.");
        var second = new FaceBoundaryUse(topology.AddCircularSeam(new(otherFrame, otherRadial.Length),
            0, Math.Tau, start, start), false);
        // The chart boundary runs along increasing U and then increasing V.
        IEnumerable<FaceBoundaryUse> positiveRound = increasing ? round : ReverseBoundaryUses(round);
        FaceBoundaryUse[] around = windsTube ? [second] : [.. positiveRound];
        FaceBoundaryUse[] across = windsTube ? [.. positiveRound] : [second];
        face.Bounds.Edges[0] = [.. around, .. across, .. ReverseBoundaryUses(around), .. ReverseBoundaryUses(across)];
        var longitude = Math.Atan2(local.Y, local.X);
        var tubeStart = Math.Atan2(local.Z, distance - torus.MajorRadius);
        return face with { Surface = TurnTorus(torus, longitude, tubeStart), Seam = new StepTorusSlitSeam() };
    }

    private static bool FollowsCircle((Point3d Center, Vector3d Normal) circle, FaceBoundaryUse[] path, Point3d first,
        StepFaceTopology topology, double tolerance)
    {
        var radius = first.OffsetFrom(circle.Center).Length;
        foreach (var use in path)
        {
            foreach (var point in SampleSlitEdge(topology.Modeled[use.Edge]))
            {
                var offset = point.OffsetFrom(circle.Center);
                if (Math.Abs(offset.Dot(circle.Normal)) > tolerance || Math.Abs(offset.Length - radius) > tolerance)
                    return false;
            }
        }
        return true;
    }

    private FaceRecord AppendTorusSlit(PreparedStepFace face, StepFaceBounds bounds, StepFaceTopology topology,
        List<LoopRecord> loops)
    {
        var tolerance = GetFaceTolerance(face.Id);
        var form = CreateAnalyticForm(face.Id, AnalyticLabel(face.Id, face.Surface), new(0, 0, Math.Tau, Math.Tau), tolerance);
        return AppendAnalyticFaceBounds(face.Id, form, null, ToParameterUses(bounds.Edges), bounds.Vertices, face.Reversed,
            topology, loops, tolerance);
    }

    private sealed record StepTorusSlitSeam() : StepFaceSeam(SurfaceParameterAxis.U);
}
