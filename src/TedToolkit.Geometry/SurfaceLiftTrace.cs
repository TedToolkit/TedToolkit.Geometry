// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the fitting and degenerate-piece handling in SmSurface::LiftCurve, USD BRep v1.0.2.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

internal abstract class SurfaceLiftTrace : ICurve3d
{
    public abstract double DomainStart { get; }
    public abstract double DomainEnd { get; }
    public abstract Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right);
    internal abstract (Point3d Point, Vector3d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side);
    public abstract CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side);

    internal static ParameterInterval ValidateInterval(BSplineCurve parameterCurve, double tolerance, ParameterInterval? interval)
    {
        ArgumentNullException.ThrowIfNull(parameterCurve);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var range = interval ?? new ParameterInterval(parameterCurve.DomainStart, parameterCurve.DomainEnd);
        if (!(parameterCurve.DomainStart <= range.Min && range.Min < range.Max &&
            range.Max <= parameterCurve.DomainEnd && double.IsFinite(range.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        return range;
    }

    internal (BSplineCurve Curve, double MaximumSampledDeviation) Fit(ParameterInterval range, double tolerance,
        ReadOnlySpan<double> breaks, IEnumerable<double> crossings)
    {
        var pieces = new List<BSplineJoinSegment>();
        var maximum = 0d;
        var start = range.Min;
        foreach (var end in crossings.Append(range.Max))
        {
            var startPoint = Evaluate(start);
            if (!IsPointSized(startPoint, start, end, tolerance / 100))
            {
                var cuts = new List<double> { start };
                foreach (var parameter in breaks)
                    if (start < parameter && parameter < end)
                        cuts.Add(parameter);
                cuts.Add(end);
                var fit = this.ApproximateAsSpline(tolerance, CollectionsMarshal.AsSpan(cuts));
                pieces.Add(new((BSplineCurve)fit.Curve));
                maximum = Math.Max(maximum, fit.MaximumSampledDeviation);
            }
            start = end;
        }
        if (pieces.Count == 0)
            throw new ArithmeticException("The surface lift has no nondegenerate pieces.");
        var curve = pieces.Count == 1 ? pieces[0].Curve : BSplineCurve.Join(CollectionsMarshal.AsSpan(pieces));
        return (curve ?? throw new ArithmeticException("The fitted surface trace pieces cannot be joined."), maximum);
    }

    private bool IsPointSized(Point3d startPoint, double start, double end, double tolerance)
    {
        for (var i = 1; i <= 10; i++)
            if (Evaluate(double.Lerp(start, end, i / 10d),
                i == 10 ? SplineKnotSide.Left : SplineKnotSide.Right).OffsetFrom(startPoint).Length > tolerance)
                return false;
        return true;
    }
}

internal sealed class SplineSurfaceLiftTrace(BSplineSurface surface, BSplineCurve parameterCurve, Bounds2d bounds,
    IReadOnlyDictionary<double, (double? U, double? V)> crossings) : SurfaceLiftTrace
{
    private readonly CurveOnSurface _curve = new(surface, parameterCurve, bounds, crossings);

    public override double DomainStart => _curve.DomainStart;
    public override double DomainEnd => _curve.DomainEnd;

    public override Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) => _curve.Evaluate(parameter, side);

    internal override (Point3d Point, Vector3d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side) =>
        _curve.EvaluateWithDerivative(parameter, side);

    public override CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side) => _curve.EvaluateJet(parameter, side);
}

