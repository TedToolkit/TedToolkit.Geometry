using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <summary>Creates a portable bicubic spline from uniformly spaced knots and the supplied control net.</summary>
    /// <inheritdoc cref="BSplineSurface.CreateCubicFromControlPoints" path="/param|/returns|/exception"/>
    public static SplineSurfaceRecord CreateCubicFromControlPoints(ReadOnlySpan<Point3d> controlPoints, int countU, int countV) =>
        (SplineSurfaceRecord)SurfaceConverter.ToRecord(BSplineSurface.CreateCubicFromControlPoints(controlPoints, countU, countV));

    /// <summary>Fits a portable spline to ordered Cartesian samples using chord-length spacing.</summary>
    /// <inheritdoc cref="BSplineSurface.ApproximateOrderedPoints" path="/param|/returns|/exception"/>
    public static SplineSurfaceRecord ApproximateOrderedPoints(ReadOnlySpan<Point3d> points, int countU, int countV,
        int degreeU = 3, int degreeV = 3) =>
        (SplineSurfaceRecord)SurfaceConverter.ToRecord(BSplineSurface.ApproximateOrderedPoints(points, countU, countV, degreeU, degreeV));

    /// <summary>Builds a portable exact circular spline wall.</summary>
    /// <inheritdoc cref="BSplineSurface.CreateConicPatch" path="/param|/returns|/exception"/>
    public static SplineSurfaceRecord CreateConicPatch(Frame3d frame, double baseRadius, double topRadius, double height,
        double startAngleRadians = 0, double endAngleRadians = Math.Tau, CircularSplineDegree degree = CircularSplineDegree.Quadratic,
        SurfaceParameterAxis angularAxis = SurfaceParameterAxis.U) =>
        (SplineSurfaceRecord)SurfaceConverter.ToRecord(BSplineSurface.CreateConicPatch(frame, baseRadius, topRadius, height,
            startAngleRadians, endAngleRadians, degree, angularAxis));

    /// <summary>Creates a portable bilinear patch on the unit parameter square.</summary>
    /// <param name="at00">The corner at U = 0, V = 0.</param>
    /// <param name="at10">The corner at U = 1, V = 0.</param>
    /// <param name="at01">The corner at U = 0, V = 1.</param>
    /// <param name="at11">The corner at U = 1, V = 1.</param>
    /// <returns>A spline surface record of degree one along each axis.</returns>
    /// <inheritdoc cref="BSplineSurface.CreateBilinear" path="/exception"/>
    public static SplineSurfaceRecord CreateBilinear(Point3d at00, Point3d at10, Point3d at01, Point3d at11) =>
        (SplineSurfaceRecord)SurfaceConverter.ToRecord(BSplineSurface.CreateBilinear(at00, at10, at01, at11));

    /// <summary>Creates a portable spline surface by extruding a spline profile.</summary>
    /// <param name="profile">The spline curve to extrude.</param>
    /// <param name="direction">The direction, normalized before applying the distance.</param>
    /// <param name="distance">The signed extrusion distance.</param>
    /// <param name="extrusionAxis">The surface parameter that advances along the extrusion.</param>
    /// <returns>The spline surface record.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The direction or distance is invalid.</exception>
    /// <inheritdoc cref="BSplineSurface.CreateExtrusion" path="/exception"/>
    public static SplineSurfaceRecord CreateExtrusion(SplineCurveRecord profile, Vector3d direction, double distance,
        SurfaceParameterAxis extrusionAxis = SurfaceParameterAxis.V)
    {
        if (!direction.TryGetLengthAndDirection(out _, out var unit))
            throw new ArgumentOutOfRangeException(nameof(direction));
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        var displacement = new Vector3d(unit.X * distance, unit.Y * distance, unit.Z * distance);
        return (SplineSurfaceRecord)SurfaceConverter.ToRecord(BSplineSurface.CreateExtrusion(
            (BSplineCurve)CurveConverter.ToKernel(profile), displacement, extrusionAxis));
    }

    /// <summary>Builds a portable ruled surface between two spline boundaries.</summary>
    /// <param name="first">The boundary at zero along the ruling direction.</param>
    /// <param name="last">The boundary at one along the ruling direction.</param>
    /// <param name="rulingDirection">The parameter that advances along the rulings.</param>
    /// <returns>The spline surface record.</returns>
    /// <inheritdoc cref="BSplineSurface.CreateRuled" path="/exception"/>
    public static SplineSurfaceRecord CreateRuled(SplineCurveRecord first, SplineCurveRecord last,
        SurfaceParameterAxis rulingDirection = SurfaceParameterAxis.V) =>
        (SplineSurfaceRecord)SurfaceConverter.ToRecord(BSplineSurface.CreateRuled(
            (BSplineCurve)CurveConverter.ToKernel(first), (BSplineCurve)CurveConverter.ToKernel(last), rulingDirection));

    /// <summary>Interpolates a portable spline skin through section curves.</summary>
    /// <param name="sections">The oriented spline curve records in skin order.</param>
    /// <returns>The spline surface record with interpolation along U.</returns>
    /// <inheritdoc cref="BSplineSurface.CreateSkin" path="/exception"/>
    public static SplineSurfaceRecord CreateSkin(ReadOnlySpan<SplineCurveRecord> sections)
    {
        var curves = new BSplineCurve[sections.Length];
        for (var i = 0; i < curves.Length; i++)
            curves[i] = (BSplineCurve)CurveConverter.ToKernel(sections[i]);
        return (SplineSurfaceRecord)SurfaceConverter.ToRecord(BSplineSurface.CreateSkin(curves));
    }
}
