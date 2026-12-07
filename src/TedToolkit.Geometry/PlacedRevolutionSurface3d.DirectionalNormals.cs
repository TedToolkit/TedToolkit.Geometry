namespace TedToolkit.Geometry;

public sealed partial class PlacedRevolutionSurface3d
{
    /// <summary>Classifies one placed-revolution isocurve, with optional clipping along the profile.</summary>
    /// <param name="axis">The varying axis in the authored U/V order.</param>
    /// <param name="fixedParameter">The constant parameter on the other axis. A closed profile parameter wraps.</param>
    /// <param name="collapsed">Whether the isocurve is constant to rounding or bounded by the requested reach.</param>
    /// <param name="range">A finite interval along the profile, clipped to its active interval. An angular query bounds the full circle.</param>
    /// <param name="reach">A finite nonnegative length in model coordinates.</param>
    /// <param name="fixedSide">The side of an interior profile knot for an angular query.</param>
    /// <returns>True when the requested isocurve can be classified.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The axis, parameter, range, reach, or knot side is invalid.</exception>
    public bool TryClassifyCollapsedIsocurve(SurfaceParameterAxis axis, double fixedParameter, out bool collapsed,
        ParameterInterval? range = null, double reach = 0, SplineKnotSide fixedSide = SplineKnotSide.Right)
    {
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        if (!double.IsFinite(fixedParameter))
            throw new ArgumentOutOfRangeException(nameof(fixedParameter));
        if (!(reach >= 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(reach));
        if (range is { } interval && (!double.IsFinite(interval.Min) || !double.IsFinite(interval.Max) || interval.HasNegativeLength))
            throw new ArgumentOutOfRangeException(nameof(range));
        if (fixedSide is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(fixedSide));
        var alongU = axis == SurfaceParameterAxis.U;
        if (alongU != ProfileParameterFirst && ProfilePeriod is null && !ProfileDomain.Contains(fixedParameter))
            throw new ArgumentOutOfRangeException(nameof(fixedParameter));
        var u = alongU ? (ProfileParameterFirst ? ProfileDomain.Min : 0) : fixedParameter;
        var v = alongU ? fixedParameter : (ProfileParameterFirst ? 0 : ProfileDomain.Min);
        var (parameter, angle) = ReadParameters(u, v);
        var axes = alongU ? SurfaceSingularDirections.U : SurfaceSingularDirections.V;
        var classified = CertifiedSplinePartials.TryEvaluateRevolution(this, parameter, angle, fixedSide, reach, [],
            out var flags, out _, axes, range);
        collapsed = classified && (flags & axes) != 0;
        return classified;
    }

    /// <summary>Classifies the generating-profile and angular isocurves after affine placement.</summary>
    /// <param name="u">The U parameter in the revolution's authored parameter order.</param>
    /// <param name="v">The V parameter in the revolution's authored parameter order.</param>
    /// <param name="directions">The axes whose isocurves are constant to rounding or bounded by the requested reach.</param>
    /// <param name="reach">A finite nonnegative length in model coordinates.</param>
    /// <param name="profileSide">The side of an interior profile knot.</param>
    /// <returns>True when both isocurves can be classified. A line or spline profile and a nonsingular placement are required.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter, reach, or profile side is invalid.</exception>
    public bool TryClassifyCollapsedIsocurves(double u, double v, out SurfaceSingularDirections directions, double reach = 0,
        SplineKnotSide profileSide = SplineKnotSide.Right)
    {
        if (!(reach >= 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(reach));
        if (profileSide is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(profileSide));
        var (parameter, angle) = ReadParameters(u, v);
        return CertifiedSplinePartials.TryEvaluateRevolution(this, parameter, angle, profileSide, reach, [],
            out directions, out _);
    }

    /// <summary>Evaluates the oriented unit normal approached along a direction in the analytic surface parameters.</summary>
    /// <param name="u">The U parameter in the revolution's authored parameter order.</param>
    /// <param name="v">The V parameter in the revolution's authored parameter order.</param>
    /// <param name="direction">A finite nonzero approach direction. The angular component is in radians.</param>
    /// <param name="normal">The unit normal carried through placement by the inverse transpose, or zero on failure.</param>
    /// <param name="order">Zero away from classified poles, the leading coefficient order at a pole, or −1 on failure.</param>
    /// <param name="reach">A finite nonnegative length in model coordinates for classifying nearly collapsed isocurves.</param>
    /// <returns>True if a normal could be resolved through order three. A line or spline profile and a nonsingular placement are required.</returns>
    /// <remarks>Closed profile parameters wrap. At interior knots the profile component of the direction selects the evaluation side.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or reach is invalid.</exception>
    public bool TryEvaluateNormalAlong(double u, double v, Vector2d direction, out Vector3d normal, out int order, double reach = 0)
    {
        if (!(reach >= 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(reach));
        var (parameter, angle) = ReadParameters(u, v);
        normal = default;
        order = -1;
        if (!SplineDirectionalNormal.IsDirection(direction))
            return false;
        var side = SplineDirectionalNormal.Side(ProfileParameterFirst ? direction.X : direction.Y);
        Span<CertifiedSplinePartials.Partial> partials = stackalloc CertifiedSplinePartials.Partial[CertifiedSplinePartials.Count];
        if (!CertifiedSplinePartials.TryEvaluateRevolution(this, parameter, angle, side, reach, partials,
                out var collapsed, out var reflected))
            return false;
        var atEnd = parameter == ProfileDomain.Max;
        if (!SplineDirectionalNormal.TryResolve(partials, direction, collapsed, ProfileParameterFirst && atEnd,
                !ProfileParameterFirst && atEnd, out normal, out order))
            return false;
        if (reflected)
            normal = normal.Scale(-1);
        return true;
    }
}
