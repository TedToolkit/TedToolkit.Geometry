// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts stored conics and their STEP charts in curve/ellipse, curve/parabola.rs and curve/hyperbola.rs.

namespace TedToolkit.Geometry.Convert;

/// <summary>The geometric class recorded by a legacy conic.</summary>
public enum LegacyConicKind
{
    /// <summary>A circle or circular arc.</summary>
    Circle,
    /// <summary>An ellipse or elliptical arc.</summary>
    Ellipse,
    /// <summary>A branch of a hyperbola.</summary>
    Hyperbola,
    /// <summary>A parabola.</summary>
    Parabola,
}

/// <summary>A stored conic with separate analytic and spline parameterizations.</summary>
public sealed class LegacyConicCurve : ICurve3d
{
    private const double AngleTolerance = 1e-12 * (180 / Math.PI);

    internal LegacyConicCurve(LegacyConicKind kind, int dimension, Frame3d frame, ParameterInterval stepDomain,
        double xLength, double yLength, bool reversed, ICurve3d spline, LegacyPolarConversion? polar)
    {
        Kind = kind;
        Dimension = dimension;
        Frame = frame;
        StepDomain = stepDomain;
        XLength = xLength;
        YLength = yLength;
        IsSplineReversed = reversed;
        Spline = spline;
        PolarConversion = polar;
        AnalyticGeometry = kind switch
        {
            LegacyConicKind.Circle when xLength == yLength => new Circle3d(frame, xLength),
            LegacyConicKind.Circle or LegacyConicKind.Ellipse => new Ellipse3d(frame, xLength, yLength),
            LegacyConicKind.Parabola => new Parabola3d(frame, xLength, stepDomain),
            _ => new Hyperbola3d(frame, xLength, yLength, stepDomain),
        };
    }

    /// <summary>Gets the record's curve class.</summary>
    public LegacyConicKind Kind { get; }

    /// <summary>Gets the record's image dimension.</summary>
    public int Dimension { get; }

    /// <summary>Gets the archived analytic placement.</summary>
    public Frame3d Frame { get; }

    /// <summary>Gets the analytic parameter interval, in degrees for a circle or ellipse.</summary>
    public ParameterInterval StepDomain { get; }

    /// <summary>Gets the underlying C# conic in its usual parameterization. Angular conics use radians.</summary>
    public ICurve3d AnalyticGeometry { get; }

    /// <summary>Gets whether the stored angular spline traverses the analytic arc backward.</summary>
    public bool IsSplineReversed { get; }

    /// <summary>Gets the spline used for ordinary geometry evaluation.</summary>
    public ICurve3d Spline { get; }

    /// <summary>Gets the stored conversion table for an angular conic.</summary>
    public LegacyPolarConversion? PolarConversion { get; }

    internal double XLength { get; }
    internal double YLength { get; }

    /// <inheritdoc/>
    public double DomainStart => Spline.DomainStart;

    /// <inheritdoc/>
    public double DomainEnd => Spline.DomainEnd;

    /// <inheritdoc/>
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        Spline.Evaluate(parameter, side);

    /// <inheritdoc/>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        Spline.EvaluateJet(parameter, side);

    /// <summary>Evaluates the point and first three derivatives in the archived analytic chart.</summary>
    /// <param name="parameter">The finite analytic parameter, in degrees for a circle or ellipse.</param>
    /// <returns>The analytic point and derivatives in the input units.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A Cartesian coordinate or derivative is nonfinite.</exception>
    public CurveDerivatives3d EvaluateStep(double parameter)
    {
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (Kind is LegacyConicKind.Parabola or LegacyConicKind.Hyperbola)
            return AnalyticGeometry.EvaluateJet(parameter, SplineKnotSide.Right);
        var angle = StepDomain.ClampPeriodic(parameter, 360);
        var radiansPerDegree = Math.PI / 180;
        var jet = PlanarConic.EvaluateAngularJet(Frame, XLength, YLength, angle * radiansPerDegree);
        return OpenConic.CheckedJet(jet.Position, jet.FirstDerivative.Scale(radiansPerDegree),
            jet.SecondDerivative.Scale(radiansPerDegree * radiansPerDegree),
            jet.ThirdDerivative.GetValueOrDefault().Scale(radiansPerDegree * radiansPerDegree * radiansPerDegree));
    }

    /// <summary>Converts the spline parameter to the archived STEP parameter.</summary>
    /// <param name="parameter">A parameter in the stored spline domain.</param>
    /// <returns>The angle in degrees for a circle or ellipse. Other conics use the legacy identity mapping.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is outside the stored spline domain.</exception>
    public double ToStepParameter(double parameter)
    {
        if (!(DomainStart <= parameter && parameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (PolarConversion is null)
            return parameter;
        if (Math.Abs(parameter - DomainStart) <= 1e-12)
            return IsSplineReversed ? StepDomain.Max : StepDomain.Min;
        if (Math.Abs(parameter - DomainEnd) <= 1e-12)
            return IsSplineReversed ? StepDomain.Min : StepDomain.Max;
        var angle = LegacyPolarConversion.ReadAngle(Frame, XLength, YLength, Spline.Evaluate(parameter));
        StepDomain.ContainsPeriodic(angle, 360, out var mapped);
        return mapped.Value;
    }

    /// <summary>Converts an archived STEP parameter to the stored spline chart.</summary>
    /// <param name="parameter">A finite analytic parameter, in degrees for an angular conic.</param>
    /// <param name="splineParameter">The mapped parameter when the conversion succeeds.</param>
    /// <returns>Whether a matching spline parameter could be found.</returns>
    /// <remarks>Angular conversion uses the recorded span first and refines against the spline when required.</remarks>
    public bool TryToSplineParameter(double parameter, out double splineParameter)
    {
        splineParameter = default;
        if (!double.IsFinite(parameter))
            return false;
        if (PolarConversion is null)
        {
            splineParameter = parameter;
            return true;
        }

        return TryToSplineParameter(parameter, PolarConversion, out splineParameter);
    }

    internal bool TryToSplineParameter(double parameter, LegacyPolarConversion polar, out double splineParameter)
    {
        splineParameter = default;
        var knots = polar.Knots;
        var angles = polar.AnglesDegrees;
        if (knots.Length < 2 || angles.Length != knots.Length)
            return false;
        var domain = new ParameterInterval(angles[0], angles[^1]);
        var angle = domain.Clamp(parameter);
        for (var i = 1; i < angles.Length; i++)
        {
            var startAngle = angles[i - 1];
            var endAngle = angles[i];
            if (angle < Math.Min(startAngle, endAngle) - AngleTolerance ||
                angle > Math.Max(startAngle, endAngle) + AngleTolerance)
                continue;
            return TryInvertSpan(angle, startAngle, endAngle, knots[i - 1], knots[i], out splineParameter);
        }
        return false;
    }

    private bool TryInvertSpan(double angle, double startAngle, double endAngle, double start, double end, out double parameter)
    {
        parameter = default;
        if (!(DomainStart <= start && start < end && end <= DomainEnd))
            return false;
        if (Math.Abs(angle - startAngle) <= AngleTolerance)
            angle = startAngle;
        else if (Math.Abs(angle - endAngle) <= AngleTolerance)
            angle = endAngle;

        var target = EvaluateStep(angle).Position;
        var halfDegrees = Math.PI / 360;
        var fromStart = Math.Sin((angle - startAngle) * halfDegrees);
        var toEnd = Math.Sin((endAngle - angle) * halfDegrees);
        var initial = fromStart + toEnd == 0 ? start :
            Math.Clamp(start + (end - start) * fromStart / (fromStart + toEnd), start, end);
        if (Matches(initial))
        {
            parameter = initial;
            return true;
        }

        // Other rational charts share the endpoints but need numerical inversion inside the span.
        var increasing = startAngle < endAngle;
        for (var i = 0; i < 56; i++)
        {
            var mid = start + (end - start) / 2;
            if (!(start < mid && mid < end))
                break;
            var point = Spline.Evaluate(mid);
            var sample = LegacyPolarConversion.ReadAngle(Frame, XLength, YLength, point);
            sample += 360 * Math.Round((angle - sample) / 360);
            if ((sample < angle) == increasing)
                start = mid;
            else
                end = mid;
        }
        var candidate = Math.Abs(AngularError(start)) <= Math.Abs(AngularError(end)) ? start : end;
        if (!Matches(candidate))
            return false;
        parameter = candidate;
        return true;

        bool Matches(double t) => Spline.Evaluate(t).OffsetFrom(target).Length <= 1e-12 * (1 + target.MaximumMagnitude);
        double AngularError(double t) =>
            Math.IEEERemainder(LegacyPolarConversion.ReadAngle(Frame, XLength, YLength, Spline.Evaluate(t)) - angle, 360);
    }
}
