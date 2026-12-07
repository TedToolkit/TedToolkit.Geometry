// Adapts the sphere-pair branch in SolidCore's surface/sphere.rs, including the WR-79 small-circle rule.

namespace TedToolkit.Geometry;

/// <summary>An exact spatial arc and its parameter curves on two rational sphere supports.</summary>
/// <param name="Curve">The exact rational spline describing the spatial arc.</param>
/// <param name="FirstParameters">The UV curve on the first sphere chart.</param>
/// <param name="SecondParameters">The UV curve on the second sphere chart.</param>
/// <param name="LiftDeviationBound">The enclosed model-space distance between either lift and the spatial spline.</param>
public sealed record SphereSphereIntersectionArc(BSplineCurve Curve, BSplineCurve FirstParameters,
    BSplineCurve SecondParameters, double LiftDeviationBound);

/// <summary>The intersection of two bounded spherical charts.</summary>
public sealed class SphereSphereIntersection
{
    private readonly SphereSphereIntersectionArc[] _arcs;
    private readonly SurfaceIntersectionSample[] _points;

    internal SphereSphereIntersection(SurfaceSplineForm first, SurfaceSplineForm second, SphereSphereIntersectionArc[] arcs,
        SurfaceIntersectionSample[] points, bool supportingSpheresCoincident = false)
    {
        FirstSphere = first;
        SecondSphere = second;
        _arcs = arcs;
        _points = points;
        SupportingSpheresCoincident = supportingSpheresCoincident;
    }

    /// <summary>Gets the rational chart for the first sphere.</summary>
    public SurfaceSplineForm FirstSphere { get; }

    /// <summary>Gets the rational chart for the second sphere.</summary>
    public SurfaceSplineForm SecondSphere { get; }

    /// <summary>Gets the nonzero-length intersection pieces with corresponding UV curves.</summary>
    public ReadOnlySpan<SphereSphereIntersectionArc> Arcs => _arcs;

    /// <summary>Gets isolated contacts with UV coordinates in the returned charts.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Points => _points;

    /// <summary>Gets whether both the centers and radii agree within tolerance, requiring a separate chart-overlap analysis.</summary>
    public bool SupportingSpheresCoincident { get; }
}

public static partial class SurfaceIntersections
{
    /// <summary>Intersects two bounded spherical patches.</summary>
    /// <param name="first">The first sphere and its angular frame.</param>
    /// <param name="firstDomain">The first longitude and latitude rectangle in radians. Longitude spans at most one turn and latitude stays within ±π/2.</param>
    /// <param name="second">The second sphere and its angular frame.</param>
    /// <param name="secondDomain">The second longitude and latitude rectangle in radians.</param>
    /// <param name="tolerance">The finite positive model-space bound for the parameter-curve lifts and near tangencies.</param>
    /// <returns>Clipped arcs, isolated contacts, or the coincident support classification.</returns>
    /// <remarks>Each chart sets its zero longitude at its supplied minimum longitude.
    /// A seam crossing or pole on either chart ends a piece. The three curves of a piece share a parameter interval.
    /// A circle whose radius is at most the tolerance is represented by a contact point on the first sphere
    /// with the corresponding limiting point parameters on the second.</remarks>
    /// <exception cref="ArgumentNullException">Either sphere is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A chart or lift cannot be represented within tolerance.</exception>
    public static SphereSphereIntersection IntersectSpheres(SphereSurface3d first, Bounds2d firstDomain,
        SphereSurface3d second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSphereDomain(firstDomain, nameof(firstDomain));
        ValidateSphereDomain(secondDomain, nameof(secondDomain));
        ValidateSectionTolerance(tolerance);
        var one = new SphereSectionChart(first, firstDomain);
        var two = new SphereSectionChart(second, secondDomain);

        var displacement = second.Frame.Origin.OffsetFrom(first.Frame.Origin);
        var distance = displacement.Length;
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The sphere centers' separation exceeds the finite range.");
        var larger = Math.Max(first.Radius, second.Radius);
        var smaller = Math.Min(first.Radius, second.Radius);
        var difference = larger - smaller;
        if (distance < tolerance && difference < tolerance)
            return new(one.Form, two.Form, [], [], supportingSpheresCoincident: true);
        var outside = (distance - larger) - smaller;
        var inside = difference - distance;
        if (distance == 0 || outside > tolerance || inside > tolerance)
            return new(one.Form, two.Form, [], []);
        var axis = displacement.Divide(distance);
        var halfSum = larger / 2 + smaller / 2;
        var radius = 0d;
        if (outside < 0 && inside < 0)
        {
            // The two factored Heron terms retain the gaps to external and internal tangency.
            var outerHeight = Math.Sqrt(-outside) * Math.Sqrt(halfSum / 2 + distance / 4);
            var innerFactor = Math.Sqrt(((-inside) / distance) * (1 + difference / distance));
            radius = outerHeight * innerFactor;
        }
        if (!double.IsFinite(radius))
            throw new ArithmeticException("The intersection circle radius exceeds the finite range.");
        if (radius <= tolerance)
        {
            var internalTouch = inside > outside;
            var direction = internalTouch && first.Radius < second.Radius ? axis.Scale(-1) : axis;
            var a = first.Frame.Origin.Along(direction, first.Radius);
            var b = second.Frame.Origin.Along(internalTouch ? direction : direction.Scale(-1), second.Radius);
            if (!a.IsFinite || !b.IsFinite)
                throw new ArithmeticException("The sphere contact exceeds the finite range.");
            return new(one.Form, two.Form, [], one.Contains(a) && two.Contains(b)
                ? [new(a, one.Coordinates(a), two.Coordinates(b))] : []);
        }

        var along = distance / 2 + (first.Radius - second.Radius) / distance * halfSum;
        var center = first.Frame.Origin.Along(axis, along);
        if (!Frame3d.TryCreateFromStep(center, axis, first.Frame.XAxis, out var frame))
            throw new ArithmeticException("The intersection circle frame cannot be represented.");
        var circle = new Circle3d(frame, radius);
        var cuts = new List<CircleCut>();
        one.AddBoundaryCuts(circle, cuts);
        two.AddBoundaryCuts(circle, cuts);
        var sections = ClipCircle(circle, cuts, point => one.Contains(point) && two.Contains(point));
        var arcs = Array.ConvertAll(sections.Arcs, range =>
        {
            var fit = FitCircularSection(circle, range, one, two, tolerance);
            return new SphereSphereIntersectionArc(fit.Curve, fit.FirstParameters, fit.SecondParameters!, fit.Bound);
        });
        var points = Array.ConvertAll(sections.Points, point => new SurfaceIntersectionSample(point, one.Coordinates(point), two.Coordinates(point)));
        return new(one.Form, two.Form, arcs, points);
    }
}
