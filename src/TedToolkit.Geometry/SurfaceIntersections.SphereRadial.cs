// Adapts Sphere::intersect_with_cone and the WR-704 apex clamp in SolidCore.

namespace TedToolkit.Geometry;

/// <summary>A bounded sphere and radial surface section with parameter curves in both rational charts.</summary>
/// <param name="Curve">The spatial spline over the clipped interval.</param>
/// <param name="SphereParameters">The fitted UV curve on the result's sphere chart.</param>
/// <param name="RadialParameters">The UV curve on the result's cylinder or cone chart.</param>
/// <param name="SphereLiftDeviationBound">The enclosed model-space lift deviation on the sphere.</param>
public sealed record SphereRadialIntersectionArc(BSplineCurve Curve, BSplineCurve SphereParameters,
    BSplineCurve RadialParameters, double SphereLiftDeviationBound)
{
    /// <summary>Gets the enclosed model-space lift deviation on the cylinder or cone.</summary>
    /// <remarks>Coaxial sections are exact isocurves in the radial chart.</remarks>
    public double RadialLiftDeviationBound { get; init; }
}

/// <summary>The intersection of a bounded sphere and a bounded cylinder or cone.</summary>
public sealed class SphereRadialIntersection
{
    private readonly SphereRadialIntersectionArc[] _arcs;
    private readonly SurfaceIntersectionSample[] _points;

    internal SphereRadialIntersection(SurfaceSplineForm sphere, SurfaceSplineForm radial,
        SphereRadialIntersectionArc[] arcs, SurfaceIntersectionSample[] points)
    {
        Sphere = sphere;
        Radial = radial;
        _arcs = arcs;
        _points = points;
    }

    /// <summary>Gets the rational chart for the sphere.</summary>
    public SurfaceSplineForm Sphere { get; }

    /// <summary>Gets the rational chart for the cylinder or cone.</summary>
    public SurfaceSplineForm Radial { get; }

    /// <summary>Gets the nonzero-length pieces with corresponding UV curves on shared parameter intervals.</summary>
    public ReadOnlySpan<SphereRadialIntersectionArc> Arcs => _arcs;

    /// <summary>Gets isolated contacts, including a cone apex within tolerance of the sphere.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Points => _points;
}

public static partial class SurfaceIntersections
{
    /// <summary>Intersects a bounded sphere with a bounded cylinder.</summary>
    /// <param name="sphere">The sphere and its longitude frame.</param>
    /// <param name="sphereDomain">The sphere's longitude and latitude rectangle in radians.</param>
    /// <param name="cylinder">The cylinder whose frame sets its axis and angular origin.</param>
    /// <param name="cylinderDomain">The cylinder's increasing angular interval of at most one turn in radians, and its finite height interval.</param>
    /// <param name="tolerance">The finite positive model-space bound for either chart lift.</param>
    /// <returns>Clipped sections and isolated contacts on rational charts whose zero longitudes start at the input minima.</returns>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A chart or spherical lift cannot be represented within tolerance.</exception>
    public static SphereRadialIntersection IntersectSphereCylinder(SphereSurface3d sphere, Bounds2d sphereDomain,
        CylinderSurface3d cylinder, Bounds2d cylinderDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(cylinder);
        return IntersectSphereRadial(sphere, sphereDomain, cylinder.Frame, cylinder.Radius, 0,
            cylinderDomain, nameof(cylinderDomain), tolerance);
    }

    /// <summary>Intersects a bounded sphere with a single conical nappe.</summary>
    /// <param name="sphere">The sphere and its longitude frame.</param>
    /// <param name="sphereDomain">The sphere's longitude and latitude rectangle in radians.</param>
    /// <param name="cone">The cone whose frame sets its axis and angular origin.</param>
    /// <param name="coneDomain">An increasing angle interval of at most one turn in radians, and a finite height interval with nonnegative radii.</param>
    /// <param name="tolerance">The finite positive model-space bound for either chart lift.</param>
    /// <returns>Clipped sections and isolated contacts on rational charts whose zero longitudes start at the input minima.</returns>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A chart or spherical lift cannot be represented within tolerance.</exception>
    public static SphereRadialIntersection IntersectSphereCone(SphereSurface3d sphere, Bounds2d sphereDomain,
        ConeSurface3d cone, Bounds2d coneDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(cone);
        return IntersectSphereRadial(sphere, sphereDomain, cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians,
            coneDomain, nameof(coneDomain), tolerance);
    }

    private static SphereRadialIntersection IntersectSphereRadial(SphereSurface3d sphere, Bounds2d sphereDomain,
        Frame3d frame, double radius, double halfAngle, Bounds2d radialDomain, string radialDomainName, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(sphere);
        ValidateSphereDomain(sphereDomain, nameof(sphereDomain));
        ValidateSectionTolerance(tolerance);
        var chart = new PairChart(frame, radius, halfAngle, radialDomain, radialDomainName);
        var local = chart.Frame.ToLocal(sphere.Frame.Origin);
        if (!local.IsFinite)
            throw new ArithmeticException("The sphere center cannot be represented in the section frame.");
        var sphereChart = new SphereSectionChart(sphere, sphereDomain);
        if (double.Hypot(local.X, local.Y) > Math.Min(tolerance, AngularRoundoff * Math.Max(radius, sphere.Radius)))
            return new OffAxisSphereRadialTrace(sphereChart, chart, local, sphere.Radius, radius, halfAngle, tolerance).Intersect();

        var heights = chart.Heights;
        var axisFrame = chart.Frame;
        var width = chart.Width;
        var radial = chart.Form;
        var arcs = new List<SphereRadialIntersectionArc>();
        var points = new List<SurfaceIntersectionSample>();

        // Project the sphere center onto the unit-speed generator in a meridian plane.
        var (alongRadius, alongHeight) = Math.SinCos(halfAngle);
        var signedDistance = Math.FusedMultiplyAdd(local.Z, alongRadius, radius * alongHeight);
        var distance = Math.Abs(signedDistance);
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The sphere's distance to the generator exceeds the finite range.");
        if (distance - sphere.Radius > tolerance)
            return new(sphereChart.Form, radial, [], []);
        var station = Math.FusedMultiplyAdd(-signedDistance, alongRadius, local.Z);
        var reach = distance < sphere.Radius ? CircularLineIntersection.HalfChordLength(sphere.Radius, distance) * alongHeight : 0;
        var previousHeight = double.NaN;
        AddSection(station - reach);
        if (reach > 0)
            AddSection(station + reach);
        return new(sphereChart.Form, radial, arcs.ToArray(), points.ToArray());

        void AddSection(double height)
        {
            var bounded = heights.Clamp(height);
            var sectionRadius = chart.Radius(bounded);
            if (bounded == previousHeight || Math.Abs(bounded - height) > tolerance ||
                Math.Abs(double.Hypot(sectionRadius, bounded - local.Z) - sphere.Radius) > tolerance)
                return;
            previousHeight = bounded;
            var center = axisFrame.Origin.Along(axisFrame.ZAxis, bounded);
            if (sectionRadius == 0)
            {
                if (sphereChart.Contains(center) && Math.Abs(center.OffsetFrom(sphere.Frame.Origin).Length - sphere.Radius) <= tolerance)
                    AddPoint(center, radial.ModeledDomain.U.Min);
                return;
            }

            if (!Frame3d.TryCreateFromStep(center, axisFrame.ZAxis, axisFrame.XAxis, out var circleFrame))
                throw new ArithmeticException("The intersection circle frame cannot be represented.");
            var circle = new Circle3d(circleFrame, sectionRadius);
            var cuts = new List<CircleCut> { new(0, true) };
            if (width < Math.Tau)
                cuts.Add(new(width, false));
            sphereChart.AddBoundaryCuts(circle, cuts);
            SnapRadialCuts(cuts, width);
            var sections = ClipCircle(circle, cuts, point =>
                (width == Math.Tau || CircleAngle(circle, point) <= width + AngularRoundoff) && sphereChart.Contains(point));
            foreach (var range in sections.Arcs)
            {
                var interval = new ParameterInterval(SplineU(range.Min), SplineU(range.Max));
                var leader = radial.Spline.CreateIsoCurveAtV(bounded, interval);
                var fit = FitCircularSection(circle, range, sphereChart, null, tolerance,
                    angular => leader.Extract(new(SplineU(angular.Min), SplineU(angular.Max))));
                var a = interval.Min;
                var b = interval.Max;
                var trim = new BSplineCurve(1, [new(a, bounded, 0), new(b, bounded, 0)], [a, a, b, b]);
                arcs.Add(new(leader, fit.FirstParameters, trim, fit.Bound));
            }
            foreach (var point in sections.Points)
                AddPoint(point, SplineU(CircleAngle(circle, point)));

            void AddPoint(Point3d point, double u) =>
                points.Add(new(point, sphereChart.Coordinates(point), new(u, bounded)));
        }

        double SplineU(double angle) =>
            radial.ModeledDomain.U.Clamp(radial.ToSplineParameters(new(angle, 0)).X);
    }

    private static void SnapRadialCuts(List<CircleCut> cuts, double width)
    {
        for (var i = 0; i < cuts.Count; i++)
        {
            var cut = cuts[i];
            var angle = cut.Angle;
            if (Math.Abs(angle - width) <= AngularRoundoff)
                angle = width;
            var quarter = Math.Round(angle / (Math.PI / 2)) * (Math.PI / 2);
            if (Math.Abs(angle - quarter) <= AngularRoundoff && (quarter <= width || quarter == Math.Tau))
                angle = quarter == Math.Tau ? 0 : quarter;
            cuts[i] = cut with { Angle = angle };
        }
    }
}
