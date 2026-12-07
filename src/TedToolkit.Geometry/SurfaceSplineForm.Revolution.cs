// Adapts the placed revolution in SolidCore's eval/form.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class SurfaceSplineForm
{
    private static SurfaceSplineForm BuildRevolutionFace(RevolutionFaceLabel label, Bounds2d domain, double tolerance)
    {
        var (source, modeled, u, v) = BuildRevolution(label.Revolution, domain, tolerance);
        if (source.DegreeU == 0 || source.DegreeV == 0)
            throw new ArgumentException("A face form requires positive degrees in both directions.", nameof(label));

        var points = new Point3d[source.ControlPoints.Length];
        var weights = new double[points.Length];
        var sign = Math.Sign(source.ControlPoints[0].Weight);
        for (var i = 0; i < points.Length; i++)
        {
            var point = source.ControlPoints[i];
            if (Math.Sign(point.Weight) != sign || !point.TryGetCartesianPoint(out points[i]))
                throw new ArgumentException("A face form requires a finite Cartesian net with weights of one nonzero sign.", nameof(label));
            weights[i] = Math.Abs(point.Weight);
        }
        var spline = BSplineSurface.CreateUnclamped(source.DegreeU, source.DegreeV, points, source.KnotsU, source.KnotsV, weights);
        return new(label, domain, spline, modeled, u, v);
    }

    internal static (HomogeneousBSplineSurface Spline, Bounds2d ModeledDomain) BuildHomogeneousRevolution(
        PlacedRevolutionSurface3d revolution, Bounds2d domain, double tolerance)
    {
        ValidateDomain(domain, tolerance);
        var (spline, modeled, _, _) = BuildRevolution(revolution, domain, tolerance);
        return (spline, modeled);
    }

    private static (HomogeneousBSplineSurface Spline, Bounds2d ModeledDomain, AngularAxis? U, AngularAxis? V) BuildRevolution(
        PlacedRevolutionSurface3d revolution, Bounds2d domain, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(revolution);
        var profileFirst = revolution.ProfileParameterFirst;
        var along = profileFirst ? domain.U : domain.V;
        var angles = profileFirst ? domain.V : domain.U;
        var (profile, profileRange, profileMap) = ReadRevolutionProfile(revolution.Profile, along);
        var (controls, widest) = ReadRadialControls(profile, revolution.AxisOrigin, revolution.UnitAxis);
        var reach = revolution.Placement == Transform3d.Identity ? Reach(tolerance, widest) : 0;
        var (ring, angleMap) = MakeAngularAxis(angles, reach, ArcLayout.QuarterGrid, periodic: true);
        var net = RevolveControls(controls, ring, revolution.Placement, profileFirst);
        if (profileFirst)
            return (new(profile.Degree, ring.Degree, net, profile.Knots, ring.Knots),
                new(profileRange, angleMap.Modeled), profileMap, angleMap);
        return (new(ring.Degree, profile.Degree, net, ring.Knots, profile.Knots),
            new(angleMap.Modeled, profileRange), angleMap, profileMap);
    }

    private static (HomogeneousBSplineCurve Curve, ParameterInterval Range, AngularAxis? Map) ReadRevolutionProfile(
        ICurve3d profile, ParameterInterval along)
    {
        if (profile is LineSegment3d line)
            return (line.ToBSplineCurve(along).ToHomogeneousCurve(), along, null);
        if (profile is Line3d unbounded)
        {
            if (!(along.Length > 0 && double.IsFinite(along.Length)))
                throw new ArgumentOutOfRangeException(nameof(along), "The line profile needs a finite positive-width interval.");
            return (new HomogeneousBSplineCurve(1,
                [HomogeneousPoint3d.FromCartesian(unbounded.Evaluate(along.Min)), HomogeneousPoint3d.FromCartesian(unbounded.Evaluate(along.Max))],
                [along.Min, along.Min, along.Max, along.Max]), along, null);
        }
        if (profile is Circle3d or Ellipse3d)
        {
            var (conic, interval) = profile is Circle3d circle
                ? ConicSplineForm.Create(circle, along.Min, along.Max)
                : ConicSplineForm.Create((Ellipse3d)profile, along.Min, along.Max);
            var map = new AngularAxis(new(conic.DomainStart, conic.DomainEnd), 0,
                ConicSplineForm.QuarterTurn, true, false, interval);
            return (conic, interval, map);
        }
        if (!(profile.DomainStart <= along.Min && along.Max <= profile.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(along), "The profile interval must lie inside the active support.");
        var spline = profile switch
        {
            BSplineCurve cartesian => cartesian.ToHomogeneousCurve(),
            HomogeneousBSplineCurve homogeneous => homogeneous,
            Polyline3d polyline => polyline.ToBSplineCurve().ToHomogeneousCurve(),
            Parabola3d parabola => parabola.WithDomain(along).ToBSplineCurve().ToHomogeneousCurve(),
            _ => throw new NotSupportedException($"The revolution profile {profile.GetType().Name} has no supported exact spline form."),
        };
        return (spline, along, null);
    }

    private static (RadialControl[] Controls, double Widest) ReadRadialControls(HomogeneousBSplineCurve profile,
        Point3d axisOrigin, Vector3d direction)
    {
        var origin = ScaledVector3d.From(axisOrigin.OffsetFrom(default));
        var axis = ScaledVector3d.From(direction);
        var controls = new RadialControl[profile.ControlPoints.Length];
        var widest = 0d;
        var hasFiniteRadius = false;
        var limit = ScaledNumber.From(1e-12);
        for (var i = 0; i < controls.Length; i++)
        {
            var control = profile.ControlPoints[i];
            var weight = ScaledNumber.From(control.Weight);
            var weightedOrigin = origin.Scale(weight);
            var fromAxisOrigin = ScaledVector3d.From(control.Numerator).Subtract(weightedOrigin);
            var axial = axis.Scale(axis.Dot(fromAxisOrigin));
            var radial = fromAxisOrigin.Subtract(axial);
            controls[i] = new(weightedOrigin.Add(axial), radial, axis.Cross(radial), weight);
            if (weight.IsZero)
                continue;
            var absoluteWeight = ScaledNumber.From(Math.Abs(control.Weight));
            var radius = radial.Length;
            widest = Math.Max(widest, radius.Divide(absoluteWeight).ToDouble());
            hasFiniteRadius |= !radius.MagnitudeWithin(absoluteWeight.Add(fromAxisOrigin.Length).Multiply(limit));
        }
        if (!hasFiniteRadius)
            throw new ArgumentException("The profile requires a finite control point off the revolution axis.", nameof(profile));
        return (controls, widest);
    }

    private static HomogeneousPoint3d[] RevolveControls(RadialControl[] profile, HomogeneousBSplineCurve ring,
        Transform3d placement, bool profileFirst)
    {
        var ringCount = ring.ControlPoints.Length;
        var net = new HomogeneousPoint3d[checked(ringCount * profile.Length)];
        var origin = ScaledVector3d.From(placement.Origin.OffsetFrom(default));
        var x = ScaledVector3d.From(placement.XAxis);
        var y = ScaledVector3d.From(placement.YAxis);
        var z = ScaledVector3d.From(placement.ZAxis);
        for (var i = 0; i < ringCount; i++)
        {
            var angle = ring.ControlPoints[i];
            var cosine = ScaledNumber.From(angle.Numerator.X);
            var sine = ScaledNumber.From(angle.Numerator.Y);
            var angularWeight = ScaledNumber.From(angle.Weight);
            for (var j = 0; j < profile.Length; j++)
            {
                var control = profile[j];
                // Rotate the weighted radial vector in its own plane. Translation uses the product weight.
                var rotated = control.Center.Scale(angularWeight).Add(control.Radial.Scale(cosine))
                    .Add(control.Transverse.Scale(sine));
                var weight = angularWeight.Multiply(control.Weight);
                var point = origin.Scale(weight).Add(x.Scale(rotated.X)).Add(y.Scale(rotated.Y)).Add(z.Scale(rotated.Z)).ToVector();
                var finiteWeight = weight.ToDouble();
                if (!point.IsFinite || !double.IsFinite(finiteWeight))
                    throw new ArithmeticException("A placed revolution control exceeds the finite range.");
                net[profileFirst ? j * ringCount + i : i * profile.Length + j] = new(point, finiteWeight);
            }
        }
        return net;
    }

    private readonly record struct RadialControl(ScaledVector3d Center, ScaledVector3d Radial,
        ScaledVector3d Transverse, ScaledNumber Weight);
}
