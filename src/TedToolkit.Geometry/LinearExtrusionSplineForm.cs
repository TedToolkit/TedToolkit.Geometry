// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surf_of_extrusion/p1.rs::make_nurb and its STEP/NURBS chart conversions.

namespace TedToolkit.Geometry;

/// <summary>An exact spline extrusion and the correspondence between its spline and original parameters.</summary>
public sealed partial class LinearExtrusionSplineForm
{
    internal enum ProfileMap { Identity, Circular, Hyperbolic }

    private readonly ProfileMap _profileMap;
    private readonly int _arcCount;
    private readonly double _halfSpan;
    private readonly LinearExtrusionSurface3d _extrusion;

    internal LinearExtrusionSplineForm(LinearExtrusionSurface3d extrusion, BSplineSurface spline,
        Bounds2d analyticDomain, bool swapsAxes,
        ProfileMap profileMap = ProfileMap.Identity, int arcCount = 1, double halfSpan = 0)
    {
        _extrusion = extrusion;
        Spline = spline;
        AnalyticDomain = analyticDomain;
        SplineDomain = spline.ActiveSurfaceBounds;
        SwapsAxes = swapsAxes;
        _profileMap = profileMap;
        _arcCount = arcCount;
        _halfSpan = halfSpan;
    }

    /// <summary>The exact tensor-product spline, optionally transposed.</summary>
    public BSplineSurface Spline { get; }

    /// <summary>The original profile parameters in U and translation parameters in V.</summary>
    public Bounds2d AnalyticDomain { get; }

    /// <summary>The inclusive rectangle in the spline's coordinates.</summary>
    public Bounds2d SplineDomain { get; }

    /// <summary>Whether the spline stores the profile in V and translation in U.</summary>
    public bool SwapsAxes { get; }

    /// <summary>Gets the named geometry and chart corresponding to this spline.</summary>
    public LinearExtrusionFaceLabel FaceLabel => new(_extrusion, AnalyticDomain, SwapsAxes);

    /// <summary>Maps the original profile and translation coordinates to the spline.</summary>
    /// <param name="parameters">A finite point in the inclusive analytic rectangle.</param>
    /// <returns>The corresponding spline coordinates, in the spline's axis order.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The coordinates are outside the analytic rectangle.</exception>
    public Point2d ToSplineParameters(Point2d parameters)
    {
        if (!AnalyticDomain.Contains(parameters))
            throw new ArgumentOutOfRangeException(nameof(parameters));
        var u = MapProfileParameter(parameters.X, AnalyticDomain.U, SplineProfileInterval, toSpline: true);
        return SwapsAxes ? new(parameters.Y, u) : new(u, parameters.Y);
    }

    /// <summary>Maps spline coordinates back to the original profile and translation parameters.</summary>
    /// <param name="parameters">A finite point in the inclusive spline rectangle.</param>
    /// <returns>The original coordinates. Both ends of a full turn keep their own parameters.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The coordinates are outside the spline rectangle.</exception>
    public Point2d ToAnalyticParameters(Point2d parameters)
    {
        if (!SplineDomain.Contains(parameters))
            throw new ArgumentOutOfRangeException(nameof(parameters));
        var u = SwapsAxes ? parameters.Y : parameters.X;
        var v = SwapsAxes ? parameters.X : parameters.Y;
        return new(MapProfileParameter(u, SplineProfileInterval, AnalyticDomain.U, toSpline: false), v);
    }

    private ParameterInterval SplineProfileInterval => SwapsAxes ? SplineDomain.V : SplineDomain.U;

    private double MapProfileParameter(double parameter, ParameterInterval from, ParameterInterval to, bool toSpline)
    {
        if (_profileMap == ProfileMap.Identity)
            return parameter;
        if (_profileMap == ProfileMap.Hyperbolic)
            return MapHyperbolicParameter(parameter, from, toSpline);
        var fraction = parameter == from.Max ? 1 : (parameter - from.Min) / from.Length;
        if (fraction is > 0 and < 1 && _halfSpan >= 1e-8)
            fraction = MapArcFraction(fraction, toSpline);
        return to.Evaluate(Math.Clamp(fraction, 0, 1));
    }

    private double MapArcFraction(double fraction, bool toSpline)
    {
        var index = Math.Min(_arcCount - 1, (int)(fraction * _arcCount));
        var local = Math.Clamp(fraction * _arcCount - index, 0, 1);
        double mapped;
        // A quadratic circular arc has the phase of ((1-t) + t exp(i*halfArc))².
        // Affine placement onto an ellipse leaves this parameterization unchanged.
        if (toSpline)
        {
            var first = Math.Sin(local * _halfSpan);
            var complementary = Math.Sin((1 - local) * _halfSpan);
            mapped = first / (first + complementary);
        }
        else
        {
            var (sine, cosine) = Math.SinCos(_halfSpan);
            mapped = Math.Atan2(local * sine, double.Lerp(1, cosine, local)) / _halfSpan;
        }
        return Math.Clamp((index + mapped) / _arcCount, 0, 1);
    }

    private double MapHyperbolicParameter(double parameter, ParameterInterval range, bool toSpline)
    {
        // The analytic and rational hyperbola retain the same parameter interval.
        if (_halfSpan < 1e-8 || parameter == range.Min || parameter == range.Max)
            return parameter;
        var fromStart = parameter - range.Min;
        var fromEnd = range.Max - parameter;
        var near = Math.Min(fromStart, fromEnd);
        var width = ScaledNumber.From(range.Length);
        var distance = ScaledNumber.From(near);
        double mapped;
        if (toSpline)
        {
            // Multiply by the whole interval before rounding the ratio to binary64.
            var first = near < 1e-8 ? distance.Multiply(ScaledNumber.From(.5)) : ScaledNumber.From(Math.Sinh(.5 * near));
            var other = ScaledNumber.From(Math.Sinh(.5 * (range.Length - near)));
            mapped = first.Multiply(width).Divide(first.Add(other)).ToDouble();
        }
        else
        {
            // log(1 + t (exp(h) - 1)) - log(1 + t (exp(-h) - 1)), t = near/width.
            var fraction = distance.Divide(width);
            var positive = fraction.Multiply(ScaledNumber.From(2 * Math.Sinh(.5 * _halfSpan)))
                .Multiply(ScaledNumber.From(Math.Exp(.5 * _halfSpan)));
            var negative = fraction.Multiply(ScaledNumber.From(GeometryMath.ExpMinusOne(-_halfSpan)));
            // At this size log1p(x) rounds to x. Combine the terms before a subnormal can underflow.
            mapped = positive.MagnitudeWithin(ScaledNumber.From(Math.ScaleB(1, -55)))
                ? positive.Subtract(negative).ToDouble()
                : GeometryMath.LogOnePlus(positive.ToDouble()) - GeometryMath.LogOnePlus(negative.ToDouble());
        }
        return fromStart <= fromEnd ? range.Min + mapped : range.Max - mapped;
    }
}

public sealed partial class LinearExtrusionSurface3d
{
    /// <summary>Builds a bounded exact spline extrusion with a reversible parameter correspondence.</summary>
    /// <param name="domain">The original profile and translation rectangle. Untrimmed circles and ellipses
    /// may cross their seams and cover up to one turn within floating-point rounding.</param>
    /// <param name="swapAxes">Whether to transpose the spline axes. The input rectangle remains in the authored order.</param>
    /// <returns>The exact form and maps. Circular and elliptical generators use rational arc parameters
    /// in [0, 1]. Hyperbolas keep the endpoints of the original profile interval with a rational interior map.
    /// Other supported profiles preserve their own coordinates.</returns>
    /// <exception cref="ArgumentException">The profile has an interior position break.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle is invalid or outside the supported profile range.</exception>
    /// <exception cref="NotSupportedException">The profile has no supported exact form.</exception>
    /// <exception cref="ArithmeticException">The spline controls or its arc parameters exceed the available precision.</exception>
    public LinearExtrusionSplineForm ToMappedSplineForm(Bounds2d domain, bool swapAxes = false) =>
        BuildMappedSplineForm(domain, swapAxes, out _, out _);

    internal LinearExtrusionSplineForm BuildMappedSplineForm(Bounds2d domain, bool swapAxes, out BSplineCurve generator,
        out EllipticalArc3d? arcDefinition)
    {
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)) ||
            !IsWithinProfileRange(domain.U) ||
            Profile is Circle3d or Ellipse3d && domain.Width > Math.BitIncrement(Math.Tau))
            throw new ArgumentOutOfRangeException(nameof(domain));

        arcDefinition = null;
        if (TryReadAngularProfile(domain.U, out var arc))
        {
            arcDefinition = arc;
            generator = arc.ToBSplineCurve();
            var spans = (generator.ControlPoints.Length - 1) / generator.Degree;
            return new(this, Extrude(generator), domain, swapAxes, LinearExtrusionSplineForm.ProfileMap.Circular,
                spans, Math.Abs(arc.SweepRadians) / (2 * spans));
        }
        if (Profile is Hyperbola3d hyperbola)
        {
            generator = hyperbola.WithDomain(domain.U).ToBSplineCurve();
            return new(this, Extrude(generator), domain, swapAxes, LinearExtrusionSplineForm.ProfileMap.Hyperbolic,
                halfSpan: .5 * domain.Width);
        }

        generator = TryReadSplineProfile(domain.U) ??
            throw new NotSupportedException($"The extrusion profile {Profile.GetType().Name} has no supported exact spline form.");
        return new(this, Extrude(generator), domain, swapAxes);

        BSplineSurface Extrude(BSplineCurve profile)
        {
            var surface = BSplineSurface.CreateParameterizedExtrusion(profile, TranslationPerUnit, domain.V);
            return swapAxes ? surface.SwapUV() : surface;
        }
    }
}
