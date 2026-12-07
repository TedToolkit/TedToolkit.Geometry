using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceDistances
{
    private static double BoundExtrusion(LinearExtrusionSurface3d extrusion, Point3d point, Bounds2d domain, double target)
    {
        var profile = extrusion.Profile;
        if (profile is not (Circle3d or Ellipse3d) &&
            (domain.Min.X < profile.DomainStart || domain.Max.X > profile.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(domain), "The window is outside the open extrusion profile.");

        var segments = ReadProfile(profile, domain.U);
        var query = new IntervalVector(point.X, point.Y, point.Z);
        var axis = IntervalVector.From(extrusion.TranslationPerUnit);
        var heights = domain.Height == 0 ? [domain.Min.Y] : new[] { domain.Min.Y, domain.Max.Y };
        var offset = Array.ConvertAll(heights, height => axis.Scale(height).Subtract(query));
        return BSplineSurface.GetCertifiedDistanceLowerBound(Patches(), target);

        IEnumerable<CertifiedDistancePatch> Patches()
        {
            foreach (var segment in segments)
            {
                var data = new RoundedSplineControl[checked(segment.Length * heights.Length)];
                for (var u = 0; u < segment.Length; u++)
                {
                    var control = segment[u];
                    var position = new IntervalVector(control.X, control.Y, control.Z);
                    for (var v = 0; v < heights.Length; v++)
                        data[u * heights.Length + v] = position.Add(offset[v].Scale(control.Weight)).ToControl(control.Weight);
                }
                yield return new(data, segment.Length - 1, heights.Length - 1);
            }
        }
    }

    private static double BoundRevolution(PlacedRevolutionSurface3d surface, Point3d point, Bounds2d domain, double target)
    {
        var profileWindow = surface.ProfileParameterFirst ? domain.U : domain.V;
        var angles = ReadAngular(surface.ProfileParameterFirst ? domain.V : domain.U);
        var profile = new List<RoundedSplineControl[]>();
        foreach (var range in ReadProfileRanges(surface, profileWindow))
            profile.AddRange(ReadProfile(surface.Profile, range));

        var axis = IntervalVector.From(surface.UnitAxis);
        var axisOrigin = new IntervalVector(surface.AxisOrigin.X, surface.AxisOrigin.Y, surface.AxisOrigin.Z);
        var placement = surface.Placement;
        var px = IntervalVector.From(placement.XAxis);
        var py = IntervalVector.From(placement.YAxis);
        var pz = IntervalVector.From(placement.ZAxis);
        var offset = ReadDifference(placement.Origin, point).Add(ReadLinear(axisOrigin));
        return BSplineSurface.GetCertifiedDistanceLowerBound(Patches(), target);

        IntervalVector ReadLinear(IntervalVector value) => px.Scale(value.X).Add(py.Scale(value.Y)).Add(pz.Scale(value.Z));

        IEnumerable<CertifiedDistancePatch> Patches()
        {
            foreach (var segment in profile)
            foreach (var sweep in angles)
            {
                var data = new RoundedSplineControl[checked(segment.Length * sweep.Length)];
                for (var u = 0; u < segment.Length; u++)
                {
                    var control = segment[u];
                    var radial = new IntervalVector(control.X, control.Y, control.Z).Subtract(axisOrigin.Scale(control.Weight));
                    var tangent = ReadLinear(axis.Cross(radial));
                    var axial = ReadLinear(axis.Scale(axis.Dot(radial)));
                    var linearRadial = ReadLinear(radial).Subtract(axial);
                    var fixedPart = offset.Scale(control.Weight).Add(axial);
                    for (var v = 0; v < sweep.Length; v++)
                    {
                        var angle = sweep[v];
                        var position = fixedPart.Scale(angle.Weight).Add(linearRadial.Scale(angle.X)).Add(tangent.Scale(angle.Y));
                        data[u * sweep.Length + v] = position.ToControl(control.Weight * angle.Weight);
                    }
                }
                yield return new(data, segment.Length - 1, sweep.Length - 1);
            }
        }
    }

    private static List<RoundedSplineControl[]> ReadProfile(ICurve3d profile, ParameterInterval range) =>
        CertifiedCurveSegments.TryReadProfile(profile, range, out var nets) ? nets :
            throw new NotSupportedException("The profile cannot provide finite certified Bézier pieces over the requested interval.");

    private static IEnumerable<ParameterInterval> ReadProfileRanges(PlacedRevolutionSurface3d surface, ParameterInterval range)
    {
        var natural = surface.ProfileDomain;
        if (surface.ProfilePeriod is not null)
            return PeriodicParameterMath.CoverWindow(range, natural);
        if (!natural.Contains(range.Min) || !natural.Contains(range.Max))
            throw new ArgumentOutOfRangeException(nameof(range), "The window is outside the open revolution profile.");
        return [range];
    }
}
