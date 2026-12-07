using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>Certified distance bounds on finite regions of parametric surfaces.</summary>
public static partial class SurfaceDistances
{
    /// <summary>Bounds the distance from a point to a selected region of a surface from below.</summary>
    /// <param name="surface">The spline, affine plane, ball patch, radial surface, extrusion, or placed revolution.</param>
    /// <param name="point">The finite query point in model coordinates.</param>
    /// <param name="domain">The finite closed window in the surface's original parameter units.</param>
    /// <param name="requestedLowerBound">The finite nonnegative distance to try to prove.</param>
    /// <returns>A nonnegative distance no greater than the distance to the selected surface region.</returns>
    /// <remarks>Uses outward-rounded homogeneous Bézier hulls. The returned bound can be lower than the
    /// target when the region is closer or the subdivision budget is reached.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentException">A query coordinate is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The window or requested lower bound is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface or its profile has no supported certified form.</exception>
    /// <exception cref="ArithmeticException">A parameter or control hull cannot be enclosed, or a spline weight cannot be certified nonzero.</exception>
    public static double GetDistanceLowerBound(this ISurface3d surface, Point3d point, Bounds2d domain,
        double requestedLowerBound = 0)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!point.IsFinite)
            throw new ArgumentException("The query point must be finite.", nameof(point));
        if (!(domain.IsValid && domain.IsBounded && double.IsFinite(domain.Width) && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        if (!(requestedLowerBound >= 0 && double.IsFinite(requestedLowerBound)))
            throw new ArgumentOutOfRangeException(nameof(requestedLowerBound));
        return surface switch
        {
            BSplineSurface spline => spline.GetDistanceLowerBound(point, requestedLowerBound, domain),
            BallPatchSurface3d patch => patch.Spline.GetDistanceLowerBound(point, requestedLowerBound, domain),
            HomogeneousBSplineSurface spline => BSplineSurface.GetHomogeneousDistanceLowerBound(spline, point, domain, requestedLowerBound),
            PeriodicSplineSurface3d spline => BSplineSurface.GetPeriodicDistanceLowerBound(spline, point, domain, requestedLowerBound),
            PlanarSurface3d plane => plane.GetDistanceLowerBound(point, domain, requestedLowerBound),
            CylinderSurface3d cylinder => BoundLinearRadial(cylinder.Frame, cylinder.Radius, 0, point, domain, requestedLowerBound),
            ConeSurface3d cone => BoundLinearRadial(cone.Frame, cone.RadiusAtOrigin, ReadSlope(cone), point, domain, requestedLowerBound),
            SphereSurface3d sphere => BoundCircularRadial(sphere.Frame, 0, sphere.Radius, 0, point, domain, requestedLowerBound),
            TorusSurface3d torus => BoundCircularRadial(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians,
                point, domain, requestedLowerBound),
            ToroidalSurface3d toroidal => BoundCircularRadial(toroidal.Frame, toroidal.MajorRadius, toroidal.MinorRadius, 0,
                point, domain, requestedLowerBound),
            LinearExtrusionSurface3d extrusion => BoundExtrusion(extrusion, point, domain, requestedLowerBound),
            PlacedRevolutionSurface3d revolution => BoundRevolution(revolution, point, domain, requestedLowerBound),
            _ => throw new NotSupportedException("The surface has no supported certified distance form."),
        };
    }

    private static Interval ReadSlope(ConeSurface3d cone)
    {
        if (!CertifiedCurveSegments.TrySinCos(cone.HalfAngleRadians, out var angle) || !(angle.Cos.Low > 0))
            throw new ArithmeticException("The cone slope cannot be enclosed at the available precision.");
        return angle.Sin / angle.Cos;
    }

    private static double BoundLinearRadial(Frame3d frame, double radius, Interval slope, Point3d point, Bounds2d domain,
        double target)
    {
        var lower = new RoundedSplineControl(radius + slope * domain.Min.Y, domain.Min.Y, 0, 1);
        var upper = new RoundedSplineControl(radius + slope * domain.Max.Y, domain.Max.Y, 0, 1);
        RoundedSplineControl[] meridian = domain.Height == 0 ? [lower] : [lower, upper];
        return BSplineSurface.GetCertifiedDistanceLowerBound(RadialPatches(frame, point,
            ReadAngular(domain.U), [meridian]), target);
    }

    private static double BoundCircularRadial(Frame3d frame, double majorRadius, double minorRadius, double phase,
        Point3d point, Bounds2d domain, double target)
    {
        var meridians = ReadAngular(domain.V, phase);
        foreach (var meridian in meridians)
            for (var i = 0; i < meridian.Length; i++)
            {
                var control = meridian[i];
                meridian[i] = new(majorRadius * control.Weight + minorRadius * control.X, minorRadius * control.Y, 0, control.Weight);
            }
        return BSplineSurface.GetCertifiedDistanceLowerBound(RadialPatches(frame, point, ReadAngular(domain.U), meridians), target);
    }

    private static IEnumerable<CertifiedDistancePatch> RadialPatches(Frame3d frame, Point3d point,
        List<RoundedSplineControl[]> angular, List<RoundedSplineControl[]> meridians)
    {
        var fromPoint = ReadDifference(frame.Origin, point);
        var x = IntervalVector.From(frame.XAxis);
        var y = IntervalVector.From(frame.YAxis);
        var axial = x.Cross(y);
        foreach (var sweep in angular)
        foreach (var meridian in meridians)
        {
            var patch = new RoundedSplineControl[checked(sweep.Length * meridian.Length)];
            for (var u = 0; u < sweep.Length; u++)
            {
                var angle = sweep[u];
                var radial = x.Scale(angle.X).Add(y.Scale(angle.Y));
                for (var v = 0; v < meridian.Length; v++)
                {
                    var profile = meridian[v];
                    var weight = angle.Weight * profile.Weight;
                    var offset = fromPoint.Scale(weight).Add(radial.Scale(profile.X)).Add(axial.Scale(angle.Weight * profile.Y));
                    patch[u * meridian.Length + v] = offset.ToControl(weight);
                }
            }
            yield return new(patch, sweep.Length - 1, meridian.Length - 1);
        }
    }

    private static List<RoundedSplineControl[]> ReadAngular(ParameterInterval range, double phase = 0) =>
        CertifiedCurveSegments.TryReadAngular(range, phase, out var nets) ? nets :
            throw new ArithmeticException("The angular interval cannot be certified at the available precision.");

    private static IntervalVector ReadDifference(Point3d a, Point3d b) =>
        new((Interval)a.X - b.X, (Interval)a.Y - b.Y, (Interval)a.Z - b.Z);

    private readonly record struct IntervalVector(Interval X, Interval Y, Interval Z)
    {
        internal static IntervalVector From(Vector3d value) => new(value.X, value.Y, value.Z);
        internal IntervalVector Scale(Interval factor) => new(X * factor, Y * factor, Z * factor);
        internal IntervalVector Add(IntervalVector other) => new(X + other.X, Y + other.Y, Z + other.Z);
        internal IntervalVector Subtract(IntervalVector other) => new(X - other.X, Y - other.Y, Z - other.Z);
        internal Interval Dot(IntervalVector other) => X * other.X + Y * other.Y + Z * other.Z;
        internal IntervalVector Cross(IntervalVector other) =>
            new(Y * other.Z - Z * other.Y, Z * other.X - X * other.Z, X * other.Y - Y * other.X);
        internal RoundedSplineControl ToControl(Interval weight) => new(X, Y, Z, weight);
    }
}
