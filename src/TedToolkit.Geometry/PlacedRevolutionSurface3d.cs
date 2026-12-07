// Adapts EvalSurface::Revolved in SolidCore's eval/spline.rs and its periodic profile rule in eval/uv.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents a profile revolved about an axis and mapped by a placement.</summary>
/// <remarks>The angle is in radians. A conic or closed, clamped spline profile wraps along its parameter axis.</remarks>
public sealed partial class PlacedRevolutionSurface3d : ISurface3d
{
    private readonly Vector3d _unitAxis;
    private readonly bool _continueOpenProfile;

    /// <summary>Creates a placed revolution of a parameterized spatial profile.</summary>
    /// <param name="profile">The generating curve in its original coordinates and parameter units.</param>
    /// <param name="axisOrigin">A finite point on the axis of revolution in profile coordinates.</param>
    /// <param name="axisDirection">The finite, nonzero revolution direction. Its length is preserved for exchange.</param>
    /// <param name="placement">The finite matrix applied after rotation. Evaluation uses its affine part.</param>
    /// <param name="profileParameterFirst">True when U follows the profile and V is the angle. Otherwise U is the angle.</param>
    /// <exception cref="ArgumentNullException">The profile is null.</exception>
    /// <exception cref="ArgumentException">The profile, nesting depth, axis, or matrix is invalid.</exception>
    public PlacedRevolutionSurface3d(ICurve3d profile, Point3d axisOrigin, Vector3d axisDirection,
        Transform3d placement, bool profileParameterFirst = false)
        : this(profile, axisOrigin, axisDirection, placement, profileParameterFirst, continueOpenProfile: false)
    {
    }

    private PlacedRevolutionSurface3d(ICurve3d profile, Point3d axisOrigin, Vector3d axisDirection,
        Transform3d placement, bool profileParameterFirst, bool continueOpenProfile)
    {
        ArgumentNullException.ThrowIfNull(profile);
        GeometryDepth = GeometryNesting.Include(profile, nameof(profile));
        if (!(profile.DomainStart < profile.DomainEnd) ||
            profile is Circle3d { Radius: <= 0 } or Ellipse3d { XRadius: <= 0 } or Ellipse3d { YRadius: <= 0 })
            throw new ArgumentException("The profile requires a regular conic or a curve with an increasing domain.", nameof(profile));
        if (profile is LineSegment3d segment && (!segment.Start.IsFinite || !segment.End.IsFinite))
            throw new ArgumentException("The segment endpoints must be finite.", nameof(profile));
        if (!axisOrigin.IsFinite)
            throw new ArgumentException("The axis origin must be finite.", nameof(axisOrigin));
        if (!axisDirection.TryNormalizeDirection(out _unitAxis))
            throw new ArgumentException("The axis direction must be finite and nonzero.", nameof(axisDirection));
        Span<double> matrix = stackalloc double[16];
        placement.CopyRowVectorMatrixTo(matrix);
        foreach (var element in matrix)
            if (!double.IsFinite(element))
                throw new ArgumentException("The placement matrix must be finite.", nameof(placement));

        Profile = profile;
        AxisOrigin = axisOrigin;
        AxisDirection = axisDirection;
        Placement = placement;
        ProfileParameterFirst = profileParameterFirst;
        ProfileDomain = new(profile.DomainStart, profile.DomainEnd);
        ProfilePeriod = profile is Circle3d or Ellipse3d || SplineClosure.IsClosed(profile) ? ProfileDomain.Length : null;
        _continueOpenProfile = continueOpenProfile;
    }

    internal PlacedRevolutionSurface3d WithProfileContinuation() => _continueOpenProfile ? this :
        new(Profile, AxisOrigin, AxisDirection, Placement, ProfileParameterFirst, continueOpenProfile: true);

    /// <summary>Gets the unrotated profile before placement.</summary>
    public ICurve3d Profile { get; }

    internal int GeometryDepth { get; }

    /// <summary>Gets a point on the axis of revolution.</summary>
    public Point3d AxisOrigin { get; }

    /// <summary>Gets the authored direction of the axis of revolution.</summary>
    public Vector3d AxisDirection { get; }

    /// <summary>Gets the placement after rotation, including all stored homogeneous coefficients.</summary>
    public Transform3d Placement { get; }

    /// <summary>Gets whether U follows the profile. V follows the profile when false.</summary>
    public bool ProfileParameterFirst { get; }

    /// <summary>Gets the original active interval of the profile.</summary>
    public ParameterInterval ProfileDomain { get; }

    /// <summary>Gets the wrapping period of a closed profile, or null for an open profile.</summary>
    public double? ProfilePeriod { get; }

    internal Vector3d UnitAxis => _unitAxis;

    /// <summary>Builds the exact homogeneous form on the common quarter arcs.</summary>
    /// <param name="domain">The analytic rectangle in this revolution's U/V order. The line profile parameter may extend past its segment.</param>
    /// <param name="tolerance">The finite nonnegative model tolerance for selecting quarter lines when placement is the identity.</param>
    /// <returns>The spline and its modeled rectangle in spline coordinates, preserving the signs of the profile weights.</returns>
    /// <exception cref="ArgumentException">The domain is invalid or the profile has no finite control off the revolution axis.</exception>
    /// <exception cref="NotSupportedException">The profile cannot supply an exact supported spline form.</exception>
    /// <exception cref="ArithmeticException">The surface control net exceeds the available precision.</exception>
    public (HomogeneousBSplineSurface Spline, Bounds2d ModeledDomain) ToHomogeneousSplineForm(Bounds2d domain, double tolerance = 0) =>
        SurfaceSplineForm.BuildHomogeneousRevolution(this, domain, tolerance);

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is invalid or outside the open profile domain.</exception>
    /// <exception cref="ArithmeticException">The profile or placed point has no finite Cartesian value.</exception>
    public Point3d Evaluate(double u, double v)
    {
        if (_continueOpenProfile)
            return EvaluateProfilePartials(u, v, continueEndSpans: true).Point;
        var (parameter, angle) = ReadParameters(u, v);
        var rotated = Rotate(Profile.Evaluate(parameter).OffsetFrom(AxisOrigin), Math.SinCos(angle));
        var point = Placement.Transform(AxisOrigin.Along(rotated, 1));
        if (!point.IsFinite)
            throw new ArithmeticException("The placed surface point exceeds the finite coordinate range.");
        return point;
    }

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is invalid or outside the open profile domain.</exception>
    /// <exception cref="ArithmeticException">The profile or placed derivatives have no finite Cartesian value.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        EvaluateProfilePartials(u, v, _continueOpenProfile);

    internal (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateContinuedProfile(double u, double v) =>
        EvaluateProfilePartials(u, v, continueEndSpans: true);

    private (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateProfilePartials(double u, double v, bool continueEndSpans)
    {
        var (parameter, angle) = ReadParameters(u, v, continueEndSpans);
        var (profilePoint, tangent) = Profile switch
        {
            BSplineCurve spline when continueEndSpans => spline.EvaluateExtrapolatedWithDerivative(parameter),
            BSplineCurve spline => spline.EvaluateWithDerivative(parameter),
            HomogeneousBSplineCurve spline when _continueOpenProfile => EvaluateSpline(spline, parameter),
            HomogeneousBSplineCurve spline => spline.EvaluateWithDerivative(parameter),
            LineSegment3d line when continueEndSpans => (line.Start.Along(line.End.OffsetFrom(line.Start), parameter), line.End.OffsetFrom(line.Start)),
            LineSegment3d line => (line.Evaluate(parameter), line.End.OffsetFrom(line.Start)),
            _ => EvaluateProfile(parameter),
        };
        var trig = Math.SinCos(angle);
        var rotated = Rotate(profilePoint.OffsetFrom(AxisOrigin), trig);
        var point = Placement.Transform(AxisOrigin.Along(rotated, 1));
        var ds = Placement.Transform(Rotate(tangent, trig));
        var da = Placement.Transform(_unitAxis.Cross(rotated));
        if (!point.IsFinite || !ds.IsFinite || !da.IsFinite)
            throw new ArithmeticException("The placed surface exceeds the finite coordinate range.");
        return ProfileParameterFirst ? (point, ds, da) : (point, da, ds);

        (Point3d Position, Vector3d Tangent) EvaluateProfile(double t)
        {
            var jet = Profile.EvaluateJet(t, SplineKnotSide.Right);
            return (jet.Position, jet.FirstDerivative);
        }

        static (Point3d Position, Vector3d Tangent) EvaluateSpline(HomogeneousBSplineCurve spline, double t)
        {
            Span<Vector3d> derivative = stackalloc Vector3d[1];
            var point = spline.EvaluateDerivatives(t, derivative, SplineKnotSide.Right, extrapolate: true);
            return (point, derivative[0]);
        }
    }

    internal SurfaceDerivatives3d EvaluateJet(double u, double v, SplineKnotSide profileSide = SplineKnotSide.Right,
        bool continueEndSpans = false)
    {
        var (parameter, angle) = ReadParameters(u, v, continueEndSpans);
        var profile = continueEndSpans
            ? EvaluateProfileSecondPartials(parameter, profileSide)
            : Profile.EvaluateJet(parameter, profileSide);
        var trig = Math.SinCos(angle);
        var radius = Rotate(profile.Position.OffsetFrom(AxisOrigin), trig);
        var tangent = Rotate(profile.FirstDerivative, trig);
        var angular = _unitAxis.Cross(radius);
        var point = Placement.Transform(AxisOrigin.Along(radius, 1));
        var ds = Placement.Transform(tangent);
        var da = Placement.Transform(angular);
        var dss = Placement.Transform(Rotate(profile.SecondDerivative, trig));
        var dsa = Placement.Transform(_unitAxis.Cross(tangent));
        var daa = Placement.Transform(_unitAxis.Cross(angular));
        return ProfileParameterFirst ? new(point, ds, da, dss, dsa, daa) : new(point, da, ds, daa, dsa, dss);
    }

    private CurveDerivatives3d EvaluateProfileSecondPartials(double parameter, SplineKnotSide side)
    {
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        var extrapolate = !ProfileDomain.Contains(parameter);
        var point = Profile switch
        {
            BSplineCurve spline => spline.EvaluateDerivatives(parameter, derivatives, side, extrapolate),
            HomogeneousBSplineCurve spline => spline.EvaluateDerivatives(parameter, derivatives, side, extrapolate),
            LineSegment3d line => EvaluateLine(line, parameter, derivatives),
            _ => throw new NotSupportedException("The profile does not have a spline continuation."),
        };
        return new(point, derivatives[0], derivatives[1]);

        static Point3d EvaluateLine(LineSegment3d line, double parameter, Span<Vector3d> derivatives)
        {
            derivatives[0] = line.End.OffsetFrom(line.Start);
            derivatives[1] = default;
            return line.Start.Along(derivatives[0], parameter);
        }
    }

    private (double Parameter, double Angle) ReadParameters(double u, double v, bool continueEndSpans = false)
    {
        if (!double.IsFinite(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!double.IsFinite(v))
            throw new ArgumentOutOfRangeException(nameof(v));

        var (parameter, angle) = ProfileParameterFirst ? (u, v) : (v, u);
        if (ProfileDomain.Contains(parameter))
            return (parameter, angle);
        if (ProfilePeriod is null)
        {
            if (continueEndSpans)
                return (parameter, angle);
            throw new ArgumentOutOfRangeException(ProfileParameterFirst ? nameof(u) : nameof(v));
        }
        return (PeriodicParameterMath.WrapInto(parameter, ProfileDomain), angle);
    }

    private Vector3d Rotate(Vector3d vector, (double Sin, double Cos) angle) =>
        vector.Scale(angle.Cos)
            .Add(_unitAxis.Cross(vector).Scale(angle.Sin))
            .Add(_unitAxis.Scale(_unitAxis.Dot(vector) * (1 - angle.Cos)));
}
