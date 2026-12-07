// Adapts closed_at_poles, on_meridian, and meridian_slit in solidcore-step/src/assembly/seams.rs. See NOTICE.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private PreparedStepFace CompletePolarSlit(PreparedStepFace face, StepFaceTopology topology, double tolerance)
    {
        if (ReadSlitPath(face.Bounds) is not { } path)
            return face;
        if (face.Surface is BSplineSurface spline)
        {
            var support = new PeriodicSplineSurface3d(spline);
            if (!support.IsPeriodicU || support.IsPeriodicV ||
                !spline.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, support.DomainV.Min, out var lower) || !lower ||
                !spline.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, support.DomainV.Max, out var upper) || !upper)
                return face;
            return ExtendPolarSlit(face, path, spline, new(support.DomainU, support.DomainV), null, topology, tolerance);
        }
        if (face.Surface is not PlacedRevolutionSurface3d { ProfileParameterFirst: false, ProfilePeriod: null } revolution ||
            revolution.Placement != Transform3d.Identity)
            return face;

        var profile = revolution.ProfileDomain;
        if (!double.IsFinite(profile.Length) || !revolution.AxisDirection.TryNormalizeDirection(out var axis))
            return face;
        var south = revolution.Evaluate(0, profile.Min);
        var north = revolution.Evaluate(0, profile.Max);
        if (!OnAxis(south) || !OnAxis(north))
            return face;

        var projector = new SurfaceProjector(revolution);
        foreach (var use in path)
        {
            foreach (var point in SampleSlitEdge(topology.Modeled[use.Edge]))
            {
                if (point.OffsetFrom(south).Length <= tolerance || point.OffsetFrom(north).Length <= tolerance)
                    continue;
                if (!projector.TryProject(point, out var sample, tolerance))
                    throw new StepGeometryException(face.Id, "The slit cannot be projected onto its revolution support.");
                var u = sample.Parameters.X;
                var form = CreateAnalyticForm(face.Id, new RevolutionFaceLabel(revolution),
                    new(u, profile.Min, u + Math.Tau, profile.Max), tolerance);
                return ExtendPolarSlit(face, path, form.Spline, form.ModeledDomain, form, topology, tolerance);
            }
        }
        throw new StepGeometryException(face.Id, "The slit does not define a meridian between the revolution's poles.");

        bool OnAxis(Point3d point)
        {
            var offset = point.OffsetFrom(revolution.AxisOrigin);
            return offset.Cross(axis).Length <= 1e-9 * (1 + offset.Length);
        }
    }

    private static PreparedStepFace ExtendPolarSlit(PreparedStepFace face, FaceBoundaryUse[] path, BSplineSurface spline,
        Bounds2d domain, SurfaceSplineForm? form, StepFaceTopology topology, double tolerance)
    {
        var meridian = spline.CreateIsoCurveAtU(domain.Min.X, domain.V);
        var lower = meridian.Evaluate(domain.Min.Y);
        var upper = meridian.Evaluate(domain.Max.Y, SplineKnotSide.Left);
        var options = new CurvePointDropOptions(CurvePointQuery.Intersect, tolerance);
        foreach (var use in path)
        {
            double? seed = null;
            foreach (var point in SampleSlitEdge(topology.Modeled[use.Edge]))
            {
                var hit = meridian.DropPoint(point, options with { InitialParameter = seed }).Solution;
                if (hit is null)
                    throw new StepGeometryException(face.Id, "The slit does not lie on the support's meridian seam.");
                seed = hit.Value.Parameters.Min;
            }
        }

        var first = topology.StartVertex(path[0]);
        var last = topology.StartVertex(path[^1] with { IsReversed = !path[^1].IsReversed });
        var from = MeridianParameter(first);
        var to = MeridianParameter(last);
        if (from == to)
            throw new StepGeometryException(face.Id, "The slit must have distinct meridian endpoints.");
        if (from > to)
        {
            path = [.. ReverseBoundaryUses(path)];
            (first, last) = (last, first);
            (from, to) = (to, from);
        }

        var extended = new List<FaceBoundaryUse>(path.Length + 2);
        if (from > domain.Min.Y)
        {
            var vertex = topology.AddVertex(lower);
            var edge = meridian.Extract(new(domain.Min.Y, from));
            extended.Add(new(topology.AddSeam(edge, vertex, first), false));
            topology.SetVertexReach(first, meridian.Evaluate(from), tolerance);
        }
        extended.AddRange(path);
        if (to < domain.Max.Y)
        {
            var vertex = topology.AddVertex(upper);
            var edge = meridian.Extract(new(to, domain.Max.Y));
            extended.Add(new(topology.AddSeam(edge, last, vertex), false));
            topology.SetVertexReach(last, meridian.Evaluate(to), tolerance);
        }

        face.Bounds.Edges[0] = [.. extended, .. ReverseBoundaryUses(extended)];
        return face with { Seam = new StepPolarSlitSeam(domain, form) };

        double MeridianParameter(int index)
        {
            var vertex = topology.Vertex(index);
            var point = Read(vertex.Point);
            var reach = Math.Max(vertex.Tolerance, tolerance);
            if (point.OffsetFrom(lower).Length <= reach)
                return domain.Min.Y;
            if (point.OffsetFrom(upper).Length <= reach)
                return domain.Max.Y;
            return meridian.DropPoint(point, options with { DistanceTolerance = reach }).Solution?.Parameters.Min ??
                throw new StepGeometryException(face.Id, "A slit vertex is off the meridian seam.");
        }
    }

    private FaceRecord AppendPolarSlit(PreparedStepFace face, StepFaceBounds bounds, StepPolarSlitSeam seam,
        StepFaceTopology topology, List<LoopRecord> loops)
    {
        if (seam.Form is { } form)
            return AppendAnalyticFaceBounds(face.Id, form, null, ToParameterUses(bounds.Edges), bounds.Vertices,
                face.Reversed, topology, loops, GetFaceTolerance(face.Id));
        return AppendSplineFace(face.Id, face.SupportId, (BSplineSurface)face.Surface, bounds, face.Reversed, topology,
            loops, seam.Domain);
    }

    private sealed record StepPolarSlitSeam(Bounds2d Domain, SurfaceSplineForm? Form) : StepFaceSeam(SurfaceParameterAxis.U);
}
