// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts sampling and iso-side classification in SolidCore's topology/trimming_tools/curve_loops.rs.

namespace TedToolkit.Geometry;

public sealed partial class TrimCurveLoops
{
    /// <summary>Samples two UV positions near a parameter on a trim use.</summary>
    /// <remarks>At a junction, one sample lies on the neighbor in that loop.</remarks>
    public (Point2d First, Point2d Second) SampleNearbyPoints(ReadOnlySpan<ICurve2d> curves, int position, double parameter)
    {
        var (first, second) = GetSamples(curves, position, parameter, static curve => new(curve.DomainStart, curve.DomainEnd));
        return (curves[first.Curve].Evaluate(first.Parameter), curves[second.Curve].Evaluate(second.Parameter));
    }

    /// <summary>Samples two spatial positions near a parameter on a trim use.</summary>
    /// <remarks>At a junction, one sample lies on the neighbor in that loop.</remarks>
    public (Point3d First, Point3d Second) SampleNearbyPoints(ReadOnlySpan<ICurve3d> curves, int position, double parameter)
    {
        var (first, second) = GetSamples(curves, position, parameter, static curve => new(curve.DomainStart, curve.DomainEnd));
        return (curves[first.Curve].Evaluate(first.Parameter), curves[second.Curve].Evaluate(second.Parameter));
    }

    /// <summary>Determines whether the neighboring UV samples both lie strictly on the same side of an isocurve.</summary>
    public bool IsSameSideIntersection(ReadOnlySpan<ICurve2d> curves, int position, double parameter,
        SurfaceParameterAxis axis, double fixedParameter)
    {
        var (first, second) = SampleNearbyPoints(curves, position, parameter);
        return OnSameSide(first, second, axis, fixedParameter);
    }

    /// <summary>Projects neighboring spatial samples into a spline chart and tests their sides of an isocurve.</summary>
    /// <returns>True when both projected samples lie strictly on the same side. An unsuccessful projection returns false.</returns>
    public bool IsSameSideIntersection(ReadOnlySpan<ICurve3d> curves, int position, double parameter,
        SurfaceParameterAxis axis, double fixedParameter, BSplineSurface surface, Bounds2d? domain = null,
        double tolerance = Brep.DefaultTolerance)
    {
        ArgumentNullException.ThrowIfNull(surface);
        var (first, second) = SampleNearbyPoints(curves, position, parameter);
        return surface.TryDropPoint(first, out var a, domain, SurfacePointDropMode.OnSurface, tolerance) &&
            surface.TryDropPoint(second, out var b, domain, SurfacePointDropMode.OnSurface, tolerance) &&
            OnSameSide(a.Parameters, b.Parameters, axis, fixedParameter);
    }

    private ((int Curve, double Parameter) First, (int Curve, double Parameter) Second) GetSamples<T>(
        ReadOnlySpan<T> curves, int position, double parameter, Func<T, ParameterInterval> getDomain) where T : class
    {
        var loop = FindLoop(position);
        var index = _curves[position].CurveIndex;
        var domain = ReadDomain(curves, index, getDomain);
        if (!double.IsFinite(parameter) || !domain.Contains(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (domain.Contains(parameter, -domain.Length / 1000))
            return ((index, parameter + .2 * (domain.Min - parameter)), (index, parameter + .2 * (domain.Max - parameter)));

        var atStart = parameter < domain.Midpoint;
        var first = _starts[loop];
        var last = _starts[loop + 1] - 1;
        var adjacent = atStart ? (position == first ? last : position - 1) : (position == last ? first : position + 1);
        var neighbor = _curves[adjacent];
        var other = ReadDomain(curves, neighbor.CurveIndex, getDomain);
        return ((index, domain.Evaluate(atStart ? .2 : .8)),
            (neighbor.CurveIndex, other.Evaluate(atStart != neighbor.Reversed ? .8 : .2)));
    }

    private static ParameterInterval ReadDomain<T>(ReadOnlySpan<T> curves, int index, Func<T, ParameterInterval> getDomain)
        where T : class
    {
        if ((uint)index >= (uint)curves.Length || curves[index] is not { } curve)
            throw new ArgumentException("The supplied curve collection does not contain a referenced curve.", nameof(curves));
        var domain = getDomain(curve);
        if (!(domain.Length > 0 && double.IsFinite(domain.Length)))
            throw new ArgumentException("A referenced curve requires a positive finite domain.", nameof(curves));
        return domain;
    }

    private static bool OnSameSide(Point2d first, Point2d second, SurfaceParameterAxis axis, double value)
    {
        if (!double.IsFinite(value))
            throw new ArgumentOutOfRangeException(nameof(value));
        var (a, b) = axis switch
        {
            SurfaceParameterAxis.U => (first.X, second.X),
            SurfaceParameterAxis.V => (first.Y, second.Y),
            _ => throw new ArgumentOutOfRangeException(nameof(axis)),
        };
        return a < value && b < value || a > value && b > value;
    }
}
