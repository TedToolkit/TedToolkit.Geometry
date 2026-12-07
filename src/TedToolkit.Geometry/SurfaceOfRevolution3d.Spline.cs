// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the quadratic STEP/NURBS parameter conversion of the rotational surfaces in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class SurfaceOfRevolution3d
{
    private BSplineSurface? _splineRepresentation;

    internal (double RadiusAtZero, double Slope, bool Reversed)? LinearProfile =>
        _profile is null && !_circularProfile ? (RadiusAt(0), _radiusSlope, _reverseSplineV) : null;

    internal (double MajorRadius, double MinorRadius)? CircularProfile =>
        _circularProfile ? (_firstRadius, _secondRadius) : null;

    internal BSplineCurve GetSplineGenerator()
    {
        if (_profile is { } profile)
            return profile.Extract(StepDomain.V);
        var local = CreateLocalSplineProfile(StepDomain.V);
        if (_reverseSplineV)
            local = local.Reverse();
        var world = local.ControlPoints.ToArray();
        for (var i = 0; i < world.Length; i++)
            world[i] = Frame.ToWorld(world[i]);
        return new BSplineCurve(local.Degree, world, local.Knots, local.Weights).Reparameterize(SplineDomain.V);
    }

    /// <summary>Gets the parameter rectangle used by the rational spline representation.</summary>
    /// <exception cref="ArithmeticException">The circumferential parameter range exceeds double precision.</exception>
    public Bounds2d SplineDomain
    {
        get
        {
            var uEnd = _arcLengthSweep ? _firstRadius * (StepDomain.U.Length * RadiansPerDegree) : 1;
            if (!(uEnd > 0 && double.IsFinite(uEnd)))
                throw new ArithmeticException("The circumferential parameter range exceeds double precision.");
            var v = _circularProfile && !_adjusted ? new(0, 1) : _reverseSplineV ?
                new(-StepDomain.V.Max, -StepDomain.V.Min) : StepDomain.V;
            return new(new ParameterInterval(0, uEnd), v);
        }
    }

    /// <summary>Converts STEP coordinates to the rational spline parameters for the same surface point.</summary>
    /// <param name="uDegrees">The sweep angle in degrees.</param>
    /// <param name="v">The height, meridian angle in degrees, or generating spline parameter.</param>
    /// <returns>The UV coordinates for <see cref="ToBSplineSurface"/>.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite or outside the STEP parameter rectangle.</exception>
    /// <exception cref="ArithmeticException">The circumferential parameter range exceeds double precision.</exception>
    public Point2d ConvertStepToSpline(double uDegrees, double v)
    {
        ValidateStepParameters(uDegrees, v);
        var domain = SplineDomain;
        return new(ArcParameter(uDegrees, StepDomain.U) * domain.U.Max,
            _circularProfile ? domain.V.Evaluate(ArcParameter(v, StepDomain.V)) : _reverseSplineV ? -v : v);
    }

    /// <summary>Converts rational spline coordinates to the STEP parameters for the same surface point.</summary>
    /// <param name="parameters">Finite UV coordinates in <see cref="SplineDomain"/>.</param>
    /// <returns>The sweep angle in degrees and the transverse STEP parameter.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite or outside the spline parameter rectangle.</exception>
    /// <exception cref="ArithmeticException">The circumferential parameter range exceeds double precision.</exception>
    public Point2d ConvertSplineToStep(Point2d parameters)
    {
        var domain = SplineDomain;
        if (!domain.U.Contains(parameters.X) || !domain.V.Contains(parameters.Y))
            throw new ArgumentOutOfRangeException(nameof(parameters));
        return new(ArcDegrees(parameters.X / domain.U.Max, StepDomain.U),
            _circularProfile ? ArcDegrees((parameters.Y - domain.V.Min) / domain.V.Length, StepDomain.V) :
                _reverseSplineV ? -parameters.Y : parameters.Y);
    }

    /// <summary>Creates the rational tensor-product representation of this revolution.</summary>
    /// <returns>The spline whose coordinates are given by <see cref="ConvertStepToSpline"/>.</returns>
    /// <exception cref="ArgumentException">The generating spline has a full interior break or lies on the axis.</exception>
    /// <exception cref="ArithmeticException">The spline controls, weights, or domain exceed double precision.</exception>
    public BSplineSurface ToBSplineSurface()
    {
        if (Volatile.Read(ref _splineRepresentation) is { } cached)
            return cached;
        var spline = BuildSplineSurface();
        return Interlocked.CompareExchange(ref _splineRepresentation, spline, null) ?? spline;
    }

    private BSplineSurface BuildSplineSurface()
    {
        var domain = SplineDomain;
        if (_profile is { } generator)
            return BSplineSurface.CreateRevolutionSector(generator.Extract(StepDomain.V), Frame, StepDomain.U)
                .Reparameterize(domain);

        // Build analytic control nets in the axis frame so that all controls
        // along a collapsed pole are identical before world placement.
        var spline = BSplineSurface.CreateRevolutionSector(CreateLocalSplineProfile(StepDomain.V), Frame3d.Identity, StepDomain.U)
            .Transform(Transform3d.FromFrame(Frame));
        return (_reverseSplineV ? spline.ReverseV() : spline).Reparameterize(domain);
    }

    private BSplineCurve CreateLocalSplineProfile(ParameterInterval v)
    {
        if (!_circularProfile)
            return new(1, [new(RadiusAt(v.Min), 0, v.Min), new(RadiusAt(v.Max), 0, v.Max)], [v.Min, v.Min, v.Max, v.Max]);

        var (sin, cos) = SinCosDegrees(v.Min);
        Frame3d.TryCreate(new(_firstRadius, 0, 0), new(cos, 0, sin), new(-sin, 0, cos), out var meridian);
        var profile = new CircularArc3d(new(meridian, _secondRadius), 0, v.Length * RadiansPerDegree)
            .ToBSplineCurve();
        if (_firstRadius > 0)
            return profile;

        var controls = profile.ControlPoints.ToArray();
        if (v.Min == -90)
            controls[0] = new(0, 0, -_secondRadius);
        if (v.Max == 90)
            controls[^1] = new(0, 0, _secondRadius);
        return new(profile.Degree, controls, profile.Knots, profile.Weights);
    }

    private static double ArcParameter(double degrees, ParameterInterval angles)
    {
        var sweep = angles.Length * RadiansPerDegree;
        var normalized = (degrees - angles.Min) / angles.Length;
        if (sweep < 1e-8)
            return normalized;

        var spans = CircularArc3d.QuadraticSpanCount(sweep);
        var position = normalized * spans;
        var segment = Math.Floor(position);
        var fraction = position - segment;
        // The quadratic arc parameter divides the chord between the
        // half-angle directions in proportion to their opposing sines.
        var halfAngle = sweep / (2 * spans);
        var first = Math.Sin(fraction * halfAngle);
        var second = Math.Sin((1 - fraction) * halfAngle);
        return (segment + first / (first + second)) / spans;
    }

    private static double ArcDegrees(double parameter, ParameterInterval angles)
    {
        var sweep = angles.Length * RadiansPerDegree;
        if (sweep < 1e-8)
            return angles.Evaluate(parameter);

        var spans = CircularArc3d.QuadraticSpanCount(sweep);
        var position = parameter * spans;
        var segment = Math.Floor(position);
        var fraction = position - segment;
        var halfAngle = sweep / (2 * spans);
        var (sin, cos) = Math.SinCos(halfAngle);
        var localFraction = Math.Atan2(fraction * sin, (1 - fraction) + fraction * cos) / halfAngle;
        return angles.Evaluate((segment + localFraction) / spans);
    }
}
