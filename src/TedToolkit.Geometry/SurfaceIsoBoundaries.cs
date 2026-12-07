// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts create_iso_boundaries in SolidCore's surface/surface/p9.rs.

namespace TedToolkit.Geometry;

/// <summary>Extracts the opposite isocurves of a rectangular surface chart.</summary>
public static class SurfaceIsoBoundaries
{
    /// <summary>Creates the two boundary curves at the minimum and maximum of a fixed coordinate.</summary>
    /// <param name="surface">The surface containing the chart.</param>
    /// <param name="fixedAxis">The parameter held constant on each boundary.</param>
    /// <param name="domain">The finite rectangle of the chart to bound.</param>
    /// <returns>Curves at the minimum and maximum of the fixed coordinate, using the original varying parameter.</returns>
    /// <remarks>Spline sections retain their exact control nets. Other supports are evaluated along the parameter lines.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The axis or domain is invalid or outside the spline domain.</exception>
    public static (ICurve3d Minimum, ICurve3d Maximum) CreateIsoBoundaries(this ISurface3d surface,
        SurfaceParameterAxis fixedAxis, Bounds2d domain)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ValidateRectangle(fixedAxis, domain);
        var fixedRange = fixedAxis == SurfaceParameterAxis.U ? domain.U : domain.V;
        var varying = fixedAxis == SurfaceParameterAxis.U ? domain.V : domain.U;
        return (CreateSection(surface, fixedAxis, fixedRange.Min, varying, SplineKnotSide.Right),
            CreateSection(surface, fixedAxis, fixedRange.Max, varying, SplineKnotSide.Left));
    }

    internal static ICurve3d CreateSection(ISurface3d surface, SurfaceParameterAxis fixedAxis,
        double value, ParameterInterval varying, SplineKnotSide fixedSide)
    {
        var fixedU = fixedAxis == SurfaceParameterAxis.U;
        while (surface is CurveBoundedSurface3d bounded)
            surface = bounded.BasisSurface;
        if (surface is BSplineSurface spline)
            return spline.ExtractIsocurve(value, nameof(value), varying, fixedU, fixedSide);
        if (surface is HomogeneousBSplineSurface homogeneous)
        {
            var section = homogeneous.CreateIsoCurve(fixedAxis, value, fixedSide);
            return varying.HasSameBounds(section.DomainStart, section.DomainEnd) ? section : section.Extract(varying);
        }
        if (surface is PlanarSurface3d plane)
            return fixedU ? plane.CreateIsoCurveAtU(value, varying) : plane.CreateIsoCurveAtV(value, varying);
        return new SurfaceParameterLine3d(surface,
            fixedU ? new(value, varying.Min) : new(varying.Min, value),
            fixedU ? new(value, varying.Max) : new(varying.Max, value), varying);
    }

    internal static void ValidateRectangle(SurfaceParameterAxis axis, Bounds2d domain)
    {
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        if (!(domain.IsBounded && domain.Width > 0 && double.IsFinite(domain.Width) &&
            domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));
    }
}

// A straight path through the source UV chart, optionally with both parameters varying.
internal sealed class SurfaceParameterLine3d(ISurface3d surface, Point2d start, Point2d end, ParameterInterval domain) : ICurve3d
{
    private readonly Vector2d _rate = new((end.X - start.X) / domain.Length, (end.Y - start.Y) / domain.Length);

    public double DomainStart => domain.Min;
    public double DomainEnd => domain.Max;

    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var uv = At(parameter);
        return surface.Evaluate(uv.X, uv.Y);
    }

    internal (Point3d Point, Vector3d Derivative) EvaluateWithDerivative(double parameter)
    {
        var uv = At(parameter);
        var (point, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
        return (point, AlongPath(du, dv));
    }

    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side)
    {
        var uv = At(parameter);
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        side = parameter == domain.Min ? SplineKnotSide.Right : parameter == domain.Max ? SplineKnotSide.Left : side;
        try
        {
            var sideU = _rate.X < 0 ? Flip(side) : side;
            var sideV = _rate.Y < 0 ? Flip(side) : side;
            var jet = SurfaceDifferentials.EvaluateJet(surface, uv, sideU, sideV);
            var first = AlongPath(jet.DerivativeU, jet.DerivativeV);
            var u = ScaledNumber.From(_rate.X);
            var v = ScaledNumber.From(_rate.Y);
            var second = ScaledVector3d.From(jet.DerivativeUU).Scale(u.Multiply(u))
                .Add(ScaledVector3d.From(jet.DerivativeUV).Scale(u.Multiply(v).Multiply(ScaledNumber.From(2))))
                .Add(ScaledVector3d.From(jet.DerivativeVV).Scale(v.Multiply(v))).ToVector();
            return new(jet.Position, first, second);
        }
        catch (NotSupportedException)
        {
            var (point, first) = EvaluateWithDerivative(parameter);
            var step = 6e-6 * domain.Length;
            var a = Math.Max(domain.Min, Math.Min(Math.BitDecrement(parameter), parameter - step));
            var b = Math.Min(domain.Max, Math.Max(Math.BitIncrement(parameter), parameter + step));
            var second = EvaluateWithDerivative(b).Derivative.Subtract(EvaluateWithDerivative(a).Derivative).Divide(b - a);
            return new(point, first, second);
        }
    }

    private Point2d At(double parameter)
    {
        if (!(domain.Min <= parameter && parameter <= domain.Max))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        var fraction = (parameter - domain.Min) / domain.Length;
        return new(Interpolate(start.X, end.X), Interpolate(start.Y, end.Y));

        double Interpolate(double a, double b) => a == b ? a
            : a == domain.Min && b == domain.Max ? parameter : double.Lerp(a, b, fraction);
    }

    private Vector3d AlongPath(Vector3d du, Vector3d dv) => ScaledVector3d.From(du).Scale(ScaledNumber.From(_rate.X))
        .Add(ScaledVector3d.From(dv).Scale(ScaledNumber.From(_rate.Y))).ToVector();

    private static SplineKnotSide Flip(SplineKnotSide side) =>
        side == SplineKnotSide.Left ? SplineKnotSide.Right : SplineKnotSide.Left;
}
