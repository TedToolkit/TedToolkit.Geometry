// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the circular certificate in solidcore/src/curve/proximity.rs.

namespace TedToolkit.Geometry;

public static partial class CurveProximity
{
    private static bool TryProveCircularRun(ICurve3d first, ParameterInterval firstRange, ICurve3d second,
        ParameterInterval secondRange, double distance)
    {
        var reference = ReadCircularReference(first) ?? ReadCircularReference(second);
        return reference is { } circle && TryGetCircularRunBound(first, firstRange, second, secondRange, circle, out var upperBound) &&
            upperBound <= distance;
    }

    private static bool TryGetCircularRunBound(ICurve3d first, ParameterInterval firstRange, ICurve3d second,
        ParameterInterval secondRange, Circle3d circle, out double upperBound)
    {
        upperBound = 0;
        if (!(firstRange.Length > 0 && secondRange.Length > 0))
            return false;
        try
        {
            if (!TryReadCircularSpline(first, firstRange, out var a) || !TryReadCircularSpline(second, secondRange, out var b) ||
                !a.Curve.TryGetCircularHausdorffBound(b.Curve, a.Interval, b.Interval, circle, out var bound))
                return false;
            var expanded = (RoundedInterval)bound + a.FormRoundoff + b.FormRoundoff;
            if (!double.IsFinite(expanded.High))
                return false;
            upperBound = expanded.High;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            return false;
        }
    }

    private static Circle3d? ReadCircularReference(ICurve3d curve) => curve switch
    {
        Circle3d circle when circle.Radius > 0 => circle,
        CircularArc3d arc when arc.Circle.Radius > 0 => arc.Circle,
        Ellipse3d ellipse when ellipse.XRadius > 0 && ellipse.XRadius == ellipse.YRadius =>
            new Circle3d(ellipse.Frame, ellipse.XRadius),
        EllipticalArc3d arc when arc.Ellipse.XRadius > 0 && arc.Ellipse.XRadius == arc.Ellipse.YRadius =>
            new Circle3d(arc.Ellipse.Frame, arc.Ellipse.XRadius),
        _ => null,
    };

    private static bool TryReadCircularSpline(ICurve3d curve, ParameterInterval range, out CircularProofCurve result)
    {
        result = default;
        if (!(curve.DomainStart <= range.Min && range.Max <= curve.DomainEnd))
            return false;
        if (curve is BSplineCurve spline)
        {
            result = new(spline, range, 0);
            return true;
        }
        if (range.Length >= Math.PI || range.Min < -Math.Tau || range.Max > 2 * Math.Tau)
            return false;
        var (analytic, center, reach) = curve switch
        {
            Circle3d circle => (ConicSplineForm.Create(circle, range.Min, range.Max), circle.Center, circle.Radius),
            CircularArc3d arc => (ConicSplineForm.Create(arc.Circle, range.Min, range.Max), arc.Circle.Center, arc.Circle.Radius),
            Ellipse3d ellipse => (ConicSplineForm.Create(ellipse, range.Min, range.Max), ellipse.Center,
                Math.Max(ellipse.XRadius, ellipse.YRadius)),
            EllipticalArc3d arc => (ReadCircularArcForm(arc, range), arc.Ellipse.Center,
                Math.Max(arc.Ellipse.XRadius, arc.Ellipse.YRadius)),
            _ => default,
        };
        if (analytic.Curve is null || !analytic.Curve.TryToBSplineCurve(out var finiteSpline))
            return false;
        var size = (RoundedInterval)new RoundedVector3d(center).ScaledLength().High + reach;
        // The quarter-line snap and the construction roundoff both contribute
        // to the distance between the analytic arc and its finite spline form.
        var error = ((RoundedInterval)reach * (4 * ConicSplineForm.QuarterSlack) + size * CertifiedGeometry.Gamma(64)).High;
        result = new(finiteSpline, analytic.Interval, error);
        return double.IsFinite(error);
    }

    private static (HomogeneousBSplineCurve? Curve, ParameterInterval Interval) ReadCircularArcForm(EllipticalArc3d arc,
        ParameterInterval range)
    {
        var start = Math.FusedMultiplyAdd(range.Min, arc.SweepRadians, arc.StartAngleRadians);
        var end = Math.FusedMultiplyAdd(range.Max, arc.SweepRadians, arc.StartAngleRadians);
        var angles = new ParameterInterval(start, end);
        // The certificate compares the point sets, so the rational form can use increasing angles.
        return angles.Length is > 0 and < Math.PI ? ConicSplineForm.Create(arc.Ellipse, angles.Min, angles.Max) : default;
    }

    private readonly record struct CircularProofCurve(BSplineCurve Curve, ParameterInterval Interval, double FormRoundoff);
}
