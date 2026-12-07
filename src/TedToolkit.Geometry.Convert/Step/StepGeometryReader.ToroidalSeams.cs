// Adapts torus_revolved and conic_side_arc in solidcore-step/src/topology/swept.rs
// and the revolved seam cases in assembly/seams.rs. See NOTICE.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static StepToroidalSeam? PrepareToroidalSeam(ulong id, ToroidalSurface3d surface, StepFaceBounds bounds,
        StepFaceTopology topology, double tolerance)
    {
        var chart = new BandCoordinates(surface.Frame);
        StepBandTrace? ascending = null;
        StepBandTrace? descending = null;
        var low = -1;
        var high = -1;
        for (var i = 0; i < bounds.Edges.Count; i++)
        {
            var trace = TraceBandLoop(bounds.Edges[i], chart, topology, tolerance);
            if (trace is { Direction: 1 } && ascending is null)
                (ascending, low) = (trace, i);
            else if (trace is { Direction: -1 } && descending is null)
                (descending, high) = (trace, i);
            else if (trace is not null)
                throw new StepGeometryException(id, "A toroidal face has more than one rim winding in the same direction.");
        }
        var first = ascending ?? descending;
        if (first is null)
            return null;
        var firstLoop = ascending is not null ? low : high;
        var secondLoop = ascending is not null && descending is not null ? high : -1;

        var side = ReadToroidalSide(surface, first.Vertices[0].Point);
        var branch = ToroidalProfileBranch(surface, side);
        if (!(branch.Length > 0))
            throw new StepGeometryException(id, "The toroidal profile meets the axis without a usable arc on this side.");

        var poleIndex = -1;
        StepPole? pole = null;
        if (secondLoop < 0)
        {
            var t = first.Direction > 0 ? branch.Max : branch.Min;
            var height = Math.CopySign(ToroidalAxisIntersectionHeight(surface), Math.Sin(t));
            var point = surface.Frame.Origin.Along(surface.Frame.ZAxis, height);
            pole = new(point, t);
            poleIndex = bounds.Vertices.FindIndex(vertex => vertex.Point.OffsetFrom(point).Length <= tolerance);
        }
        var clearance = ReadSeamClearance(bounds, surface.Frame, topology, tolerance, firstLoop, secondLoop, poleIndex);
        for (var q = 0; q < 4; q++)
        {
            var meridian = q * (Math.PI / 2);
            var physical = meridian + (side < 0 ? Math.PI : 0);
            if (!clearance.IsClear(physical) || !TryFindBandHit(first, physical, chart, topology, tolerance, out var start))
                continue;
            var firstPoint = At(start, topology);
            var v0 = ToroidalProfileAngle(surface, firstPoint, side, branch);
            if (pole is { } apex)
            {
                if (firstPoint.OffsetFrom(apex.Point).Length > tolerance)
                    return new(firstLoop, -1, start, null, meridian, new(v0, apex.Parameter), apex, poleIndex);
                continue;
            }
            if (!TryFindBandHit(descending!, physical, chart, topology, tolerance, out var end))
                continue;
            var secondPoint = At(end, topology);
            var v1 = ToroidalProfileAngle(surface, secondPoint, side, branch);
            if (ReadToroidalSide(surface, secondPoint) == side && v0 < v1 &&
                firstPoint.OffsetFrom(secondPoint).Length > tolerance)
                return new(firstLoop, secondLoop, start, end, meridian, new(v0, v1), null, -1);
        }
        throw new StepGeometryException(id, "The toroidal rims have no clear seam at a quarter line on the same profile branch.");
    }

    private static int ReadToroidalSide(ToroidalSurface3d surface, Point3d point)
    {
        var (positive, negative) = ToroidalBranchDistances(surface, point);
        return positive <= negative ? 1 : -1;
    }

    private static (double Positive, double Negative) ToroidalBranchDistances(ToroidalSurface3d surface, Point3d point)
    {
        var p = surface.Frame.ToLocal(point);
        var radius = double.Hypot(p.X, p.Y);
        var positive = Math.Abs(double.Hypot(radius - surface.MajorRadius, p.Z) - surface.MinorRadius);
        var negative = Math.Abs(double.Hypot(-radius - surface.MajorRadius, p.Z) - surface.MinorRadius);
        return (positive, negative);
    }

    private static ParameterInterval ToroidalProfileBranch(ToroidalSurface3d surface, int side)
    {
        var limit = Math.Atan2(ToroidalAxisIntersectionHeight(surface), -surface.MajorRadius);
        return side > 0 ? new(-limit, limit) : new(limit, Math.Tau - limit);
    }

    private static PlacedRevolutionSurface3d BoundToroidalPatch(ulong id, ToroidalSurface3d surface, StepFaceBounds bounds,
        StepFaceTopology topology, double tolerance)
    {
        if (bounds.Edges.Count == 0)
            throw new StepGeometryException(id, "A toroidal patch requires an edge boundary.");

        // Each sign describes one meridian arc of the authored circle. A point on the axis
        // belongs to both arcs, so use the residual of the whole boundary to identify the side.
        var positiveReach = 0d;
        var negativeReach = 0d;
        foreach (var point in SweepBoundaryPoints(bounds, topology))
        {
            var (positive, negative) = ToroidalBranchDistances(surface, point);
            positiveReach = Math.Max(positiveReach, positive);
            negativeReach = Math.Max(negativeReach, negative);
        }
        var side = positiveReach <= negativeReach ? 1 : -1;
        var branch = ToroidalProfileBranch(surface, side);
        if (!(Math.Min(positiveReach, negativeReach) <= tolerance && branch.Length > 0))
            throw new StepGeometryException(id, "The toroidal patch boundary does not lie on one profile branch.");
        return CreateToroidalRevolution(surface, branch, snapStart: true, snapEnd: true);
    }

    private static double ToroidalProfileAngle(ToroidalSurface3d surface, Point3d point, int side, ParameterInterval branch)
    {
        var p = surface.Frame.ToLocal(point);
        var angle = Math.Atan2(p.Z, side * double.Hypot(p.X, p.Y) - surface.MajorRadius);
        return branch.Midpoint + AngleDifference(angle, branch.Midpoint);
    }

    private static double ToroidalAxisIntersectionHeight(ToroidalSurface3d surface)
    {
        // Read the discriminant from the authored radii in the local frame. The product form
        // distinguishes a spindle barely larger than the horn, even after a large translation.
        var major = Math.Abs(surface.MajorRadius);
        var minor = surface.MinorRadius;
        return Math.Sqrt(minor - major) * Math.Sqrt(minor) * Math.Sqrt(1 + major / minor);
    }

    private FaceRecord AppendToroidalSeam(PreparedStepFace face, ToroidalSurface3d surface, StepFaceBounds bounds,
        StepToroidalSeam plan, StepFaceTopology topology, List<LoopRecord> loops)
    {
        var tolerance = GetFaceTolerance(face.Id);
        var revolution = CreateToroidalRevolution(surface, plan.Profile,
            snapStart: plan.Pole?.Parameter == plan.Profile.Min, snapEnd: plan.Pole?.Parameter == plan.Profile.Max);
        var form = CreateAnalyticForm(face.Id, new RevolutionFaceLabel(revolution),
            new(plan.Azimuth, revolution.ProfileDomain.Min, plan.Azimuth + Math.Tau, revolution.ProfileDomain.Max), tolerance);
        var first = topology.SeamVertex(plan.First);
        var rim = ReadRim(plan.FirstLoop, first);
        var profile = form.ModeledDomain.V;
        var extra = bounds.Edges.Where((_, i) => i != plan.FirstLoop && i != plan.SecondLoop).ToArray();
        var points = bounds.Vertices.Where((_, i) => i != plan.PoleBound).ToList();
        int loop;
        if (plan.Second is { } end)
        {
            var second = topology.SeamVertex(end);
            var opposite = ReadRim(plan.SecondLoop, second);
            loop = CloseBandLoop(face.Id, form.Spline, SurfaceParameterAxis.U, form.ModeledDomain.U, profile,
                rim, opposite, first, second, tolerance, topology, loops);
        }
        else
        {
            var pole = plan.Pole!.Value;
            var lowPole = pole.Parameter == plan.Profile.Min;
            var rimParameter = lowPole ? profile.Max : profile.Min;
            var poleParameter = lowPole ? profile.Min : profile.Max;
            StepVertex? authored = plan.PoleBound >= 0 ? bounds.Vertices[plan.PoleBound] : null;
            loop = ClosePoleLoop(face.Id, form.Spline, SurfaceParameterAxis.U, form.ModeledDomain.U, rim, first, rimParameter,
                authored, pole with { Parameter = poleParameter }, tolerance, topology, loops);
        }
        return AppendAnalyticFaceBounds(face.Id, form, loop, ToParameterUses(extra), points, face.Reversed, topology, loops, tolerance);

        LoopRecord ReadRim(int index, int vertex)
        {
            var boundary = RotateToVertex(face.Id, bounds.Edges[index], vertex, topology);
            var uses = Array.ConvertAll(boundary, use => new ParameterLoopUse(use.Edge, use.IsReversed));
            return BrepConverter.TryRecoverFittedParameterLoop(form.Spline, topology.Edges, uses, out var ring,
                tolerance, form.ModeledDomain)
                ? ring : throw new StepGeometryException(face.Id, "The toroidal rim cannot be lifted onto its bounded profile.");
        }
    }

    private static PlacedRevolutionSurface3d CreateToroidalRevolution(ToroidalSurface3d surface, ParameterInterval angles,
        bool snapStart, bool snapEnd)
    {
        var x = new Vector3d(1, 0, 0);
        var z = new Vector3d(0, 0, 1);
        Frame3d.TryCreate(new(surface.MajorRadius, 0, 0), x, z, out var meridian);
        var (spline, domain) = ConicSplineForm.Create(new Circle3d(meridian, surface.MinorRadius), angles.Min, angles.Max);
        var profile = spline.Extract(domain);
        if (snapStart || snapEnd)
        {
            // An exact zero radial control row makes each pole singular over all longitudes.
            var controls = profile.ControlPoints.ToArray();
            var height = ToroidalAxisIntersectionHeight(surface);
            if (snapStart)
                controls[0] = AtAxis(controls[0].Weight, angles.Min);
            if (snapEnd)
                controls[^1] = AtAxis(controls[^1].Weight, angles.Max);
            profile = new(profile.Degree, controls, profile.Knots);

            HomogeneousPoint3d AtAxis(double weight, double angle) =>
                new(new(0, 0, Math.CopySign(height, Math.Sin(angle)) * weight), weight);
        }
        var frame = surface.Frame;
        var placement = new Transform3d(frame.Origin, frame.XAxis, frame.YAxis, frame.ZAxis);
        return new(profile, default, z, placement);
    }

    private sealed record StepToroidalSeam(int FirstLoop, int SecondLoop, StepBandHit First, StepBandHit? Second, double Azimuth,
        ParameterInterval Profile, StepPole? Pole, int PoleBound) : StepFaceSeam(SurfaceParameterAxis.U);
}
