// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the separate line charts in curve/line.rs.

namespace TedToolkit.Geometry.Convert;

/// <summary>An archived generator line with its analytic interval and spline chart.</summary>
public sealed class LegacyGeneratorLine : ICurve3d
{
    internal LegacyGeneratorLine(Point3d origin, Vector3d axis, double scale, ParameterInterval stepDomain,
        ICurve3d spline, bool reversed, int dimension)
    {
        Origin = origin;
        Axis = axis;
        Scale = scale;
        StepDomain = stepDomain;
        Spline = spline;
        IsSplineReversed = reversed;
        Dimension = dimension;
    }

    /// <summary>Gets the point at STEP parameter zero.</summary>
    public Point3d Origin { get; }

    /// <summary>Gets the stored direction before applying the parametric scale.</summary>
    public Vector3d Axis { get; }

    /// <summary>Gets the stored displacement scale per STEP parameter unit.</summary>
    public double Scale { get; }

    /// <summary>Gets the stored analytic interval.</summary>
    public ParameterInterval StepDomain { get; }

    /// <summary>Gets whether the spline chart traverses the line in reverse.</summary>
    public bool IsSplineReversed { get; }

    internal ICurve3d Spline { get; }
    internal int Dimension { get; }

    /// <inheritdoc/>
    public double DomainStart => Spline.DomainStart;

    /// <inheritdoc/>
    public double DomainEnd => Spline.DomainEnd;

    /// <inheritdoc/>
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        EvaluateStep(ToStepParameter(parameter)).Position;

    /// <inheritdoc/>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var jet = EvaluateStep(ToStepParameter(parameter));
        var scale = (IsSplineReversed ? -1 : 1) * StepDomain.Length / (DomainEnd - DomainStart);
        return jet with { FirstDerivative = jet.FirstDerivative.Scale(scale) };
    }

    /// <summary>Evaluates the analytic position and derivatives at a finite parameter.</summary>
    /// <param name="parameter">The STEP parameter in the authored units.</param>
    /// <returns>The line point and derivative in the STEP chart.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The point or direction exceeds the finite range.</exception>
    public CurveDerivatives3d EvaluateStep(double parameter)
    {
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        var velocity = Axis.Scale(Scale);
        return OpenConic.CheckedJet(Origin.Along(velocity, parameter), velocity, default, default);
    }

    internal double ToStepParameter(double parameter)
    {
        if (!StepDomain.IsBounded)
            return IsSplineReversed ? -parameter : parameter;
        var width = DomainEnd - DomainStart;
        if (width < Line3d.EffectiveZero)
            return parameter;
        var fraction = IsSplineReversed ? (DomainEnd - parameter) / width : (parameter - DomainStart) / width;
        return StepDomain.Evaluate(fraction);
    }

    internal double ToSplineParameter(double parameter)
    {
        if (!StepDomain.IsBounded)
            return IsSplineReversed ? -parameter : parameter;
        var fraction = (parameter - StepDomain.Min) / StepDomain.Length;
        return new ParameterInterval(DomainStart, DomainEnd).Evaluate(IsSplineReversed ? 1 - fraction : fraction);
    }
}
