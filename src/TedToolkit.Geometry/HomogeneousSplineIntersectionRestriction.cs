// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's ssi/src/patch.rs::restrict_exact and patches/patch.rs::insert_knot.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed class HomogeneousSplineIntersectionRestriction
{
    private readonly HomogeneousBSplineSurface? _clippedSource;
    private readonly Control[] _controls;
    private readonly double[] _knotsU;
    private readonly double[] _knotsV;
    private readonly int _degreeU;
    private readonly int _degreeV;
    private readonly bool _rational;

    internal HomogeneousSplineIntersectionRestriction(HomogeneousBSplineSurface source, Bounds2d domain)
    {
        _degreeU = source.DegreeU;
        _degreeV = source.DegreeV;
        if (_degreeU < 1 || _degreeV < 1 || Math.Max(_degreeU, _degreeV) > 31)
            throw new ArithmeticException("The homogeneous spline intersection source exceeds the solver degree limits.");
        _knotsU = source.KnotsU.ToArray();
        _knotsV = source.KnotsV.ToArray();
        var countU = _knotsU.Length - _degreeU - 1;
        var countV = _knotsV.Length - _degreeV - 1;
        var controls = new Control[source.ControlPoints.Length];
        var rational = false;
        for (var i = 0; i < controls.Length; i++)
        {
            var point = source.ControlPoints[i];
            rational |= point.Weight != 1;
            controls[i] = new(point, new(point.Numerator.X, point.Numerator.Y, point.Numerator.Z, point.Weight));
        }
        _rational = rational;

        // The source's signed weights are retained until the actual V then U restriction is complete.
        // A net whose negative weights are outside the working rectangle may become positive there.
        var rows = Transpose(controls, countU, countV);
        (rows, _knotsV) = Restrict(rows, _knotsV, _degreeV, countU, domain.V);
        countV = _knotsV.Length - _degreeV - 1;
        controls = Transpose(rows, countV, countU);
        (controls, _knotsU) = Restrict(controls, _knotsU, _degreeU, countV, domain.U);

        if (!_knotsU.AsSpan().SequenceEqual(source.KnotsU) || !_knotsV.AsSpan().SequenceEqual(source.KnotsV))
            _clippedSource = source;

        var points = new Point3d[controls.Length];
        var weights = rational ? new double[controls.Length] : [];
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            if (!rational)
                control = new(control.Nominal with { Weight = 1 }, control.Bounds with { Weight = 1 });
            if (!(control.Nominal.Weight > 0 && control.Bounds.Weight.Low > 0 && control.Bounds.Weight.IsFinite &&
                  control.Bounds.X.IsFinite && control.Bounds.Y.IsFinite && control.Bounds.Z.IsFinite &&
                  control.Nominal.TryGetCartesianPoint(out points[i])))
                throw new ArithmeticException("The restricted homogeneous net has no finite Cartesian projection with proved positive weights.");
            if (rational)
                weights[i] = control.Nominal.Weight;
            controls[i] = control;
        }
        _controls = controls;
        Surface = BSplineSurface.FromControlNet(_degreeU, _degreeV, points, _knotsU, _knotsV, weights);
    }

    internal BSplineSurface Surface { get; }

    internal ReadOnlySpan<Control> Controls => _controls;

    internal SplineIntersectionControlProof ReadCell(Bounds2d domain)
    {
        var spanU = SplineBasis.FindSpan(_knotsU, _degreeU, domain.U.Min);
        var spanV = SplineBasis.FindSpan(_knotsV, _degreeV, domain.V.Min);
        if (!(domain.U.Min < domain.U.Max && domain.U.Max <= _knotsU[spanU + 1] &&
              domain.V.Min < domain.V.Max && domain.V.Max <= _knotsV[spanV + 1]))
            throw new ArithmeticException("The restricted homogeneous intersection cell crosses a source knot span.");

        var firstU = spanU - _degreeU;
        var firstV = spanV - _degreeV;
        var countU = _degreeU + 1;
        var countV = _degreeV + 1;
        var stride = Surface.ControlPointCountV;
        var origin = Surface.ControlPoints[firstU * stride + firstV];
        // Recenter the authored numerators before clipping. A world-space knot insertion
        // can widen a translated cut by an entire local crossing, which every child inherits.
        if (_clippedSource is { } source)
        {
            var knotsU = source.KnotsU;
            var knotsV = source.KnotsV;
            var sourceU = SplineBasis.FindSpan(knotsU, _degreeU, domain.U.Min) - _degreeU;
            var sourceV = SplineBasis.FindSpan(knotsV, _degreeV, domain.V.Min) - _degreeV;
            var sourceStride = knotsV.Length - _degreeV - 1;
            var authored = new RoundedSplineControl[countU * countV];
            for (var u = 0; u < countU; u++)
            for (var v = 0; v < countV; v++)
            {
                var pole = source.ControlPoints[(sourceU + u) * sourceStride + sourceV + v];
                authored[u * countV + v] = new(pole.Numerator.X, pole.Numerator.Y, pole.Numerator.Z, pole.Weight);
            }

            var local = ExtractLocal(authored, origin, sourceU, sourceV, knotsU, knotsV, domain);
            // Signed source weights may need the tighter knot-by-knot positivity proof.
            if (local.All(c => c.Weight.Low > 0 && c.Weight.IsFinite && c.X.IsFinite && c.Y.IsFinite && c.Z.IsFinite))
                return new(local, origin, _degreeU, _degreeV, _rational);
        }

        var controls = new RoundedSplineControl[countU * countV];
        for (var u = 0; u < countU; u++)
        for (var v = 0; v < countV; v++)
            controls[u * countV + v] = _controls[(firstU + u) * stride + firstV + v].Bounds;

        return new(ExtractLocal(controls, origin, firstU, firstV, _knotsU, _knotsV, domain),
            origin, _degreeU, _degreeV, _rational);
    }

    private RoundedSplineControl[] ExtractLocal(RoundedSplineControl[] controls, Point3d origin,
        int firstU, int firstV, ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV, Bounds2d domain)
    {
        var countU = _degreeU + 1;
        var countV = _degreeV + 1;
        var maximumWeight = 0d;
        var minimumWeight = double.PositiveInfinity;
        foreach (var control in controls)
        {
            maximumWeight = Math.Max(maximumWeight, control.Weight.High);
            minimumWeight = Math.Min(minimumWeight, control.Weight.Low);
        }
        var scale = ((Interval)minimumWeight).TightDivide(maximumWeight).Low > 0 ? maximumWeight : 1;
        for (var i = 0; i < controls.Length; i++)
        {
            var h = controls[i];
            var weight = h.Weight.TightDivide(scale);
            controls[i] = new(Shift(h.X, origin.X), Shift(h.Y, origin.Y), Shift(h.Z, origin.Z), weight);

            Interval Shift(Interval coordinate, double center)
            {
                // Preserve the source gap before normalizing a translated chart.
                // Dividing numerator and weight independently first can consume
                // the entire local displacement in the rounding of a world pole.
                if (center == 0)
                    return coordinate.TightDivide(scale);
                if (coordinate.Low == coordinate.High && h.Weight == (Interval)1)
                    return SplineIntersectionControlProof.DirectedDifference(coordinate.Low, center).TightDivide(scale);
                if (coordinate.Low == coordinate.High && h.Weight.Low == h.Weight.High)
                {
                    var local = Math.FusedMultiplyAdd(-center, h.Weight.Low, coordinate.Low);
                    var enclosed = Interval.Outward(local, local).TightDivide(scale);
                    if (enclosed.IsFinite)
                        return enclosed;
                }
                return coordinate.TightDivide(scale).TightSubtract(weight.TightMultiply(center));
            }
        }

        controls = BSplineSurface.ExtractAxis(controls, countU, countV, firstV, knotsV,
            domain.V.Min, domain.V.Max, alongU: false);
        controls = BSplineSurface.ExtractAxis(controls, countU, countV, firstU, knotsU,
            domain.U.Min, domain.U.Max, alongU: true);
        return controls;
    }

    private static Control[] Transpose(Control[] controls, int rows, int columns)
    {
        var result = new Control[controls.Length];
        for (var u = 0; u < rows; u++)
        for (var v = 0; v < columns; v++)
            result[v * rows + u] = controls[u * columns + v];
        return result;
    }

    private static (Control[] Controls, double[] Knots) Restrict(Control[] controls, double[] knots, int degree,
        int columns, ParameterInterval domain)
    {
        if (domain.Min > knots[degree])
            (controls, knots) = Cut(controls, knots, degree, columns, domain.Min, keepUpper: true);
        if (domain.Max < knots[^(degree + 1)])
            (controls, knots) = Cut(controls, knots, degree, columns, domain.Max, keepUpper: false);
        return (controls, knots);
    }

    private static (Control[] Controls, double[] Knots) Cut(Control[] controls, double[] knots, int degree,
        int columns, double parameter, bool keepUpper)
    {
        var (_, insertions, leftCount, rightStart, leftKnots, rightKnots) =
            SplineKnots.PrepareCurveSplit(knots, degree, parameter, 0);
        for (var i = 0; i < insertions; i++)
            (controls, knots) = InsertOne(controls, knots, degree, columns, parameter);
        return keepUpper ? (controls[(rightStart * columns)..], rightKnots) :
            (controls[..(leftCount * columns)], leftKnots);
    }

    private static (Control[] Controls, double[] Knots) InsertOne(Control[] controls, double[] knots, int degree,
        int columns, double parameter)
    {
        var span = SplineBasis.FindSpan(knots, degree, parameter);
        var grown = new Control[checked(controls.Length + columns)];
        var first = span - degree + 1;
        controls.AsSpan(0, first * columns).CopyTo(grown);
        controls.AsSpan(span * columns).CopyTo(grown.AsSpan((span + 1) * columns));
        for (var row = first; row <= span; row++)
        {
            var lower = knots[row];
            var upper = knots[row + degree];
            var alpha = (parameter - lower) / (upper - lower);
            var fraction = ((Interval)parameter).TightSubtract(lower).TightDivide(((Interval)upper).TightSubtract(lower));
            fraction = fraction.IsFinite ? new(Math.Clamp(fraction.Low, 0, 1), Math.Clamp(fraction.High, 0, 1)) : new(0, 1);
            var inverse = ((Interval)1).TightSubtract(fraction);
            inverse = new(Math.Clamp(inverse.Low, 0, 1), Math.Clamp(inverse.High, 0, 1));
            for (var column = 0; column < columns; column++)
            {
                var index = row * columns + column;
                grown[index] = Blend(controls[index - columns], controls[index], alpha, inverse, fraction);
            }
        }
        var refinedKnots = new double[knots.Length + 1];
        knots.AsSpan(0, span + 1).CopyTo(refinedKnots);
        refinedKnots[span + 1] = parameter;
        knots.AsSpan(span + 1).CopyTo(refinedKnots.AsSpan(span + 2));
        return (grown, refinedKnots);
    }

    private static Control Blend(Control a, Control b, double fraction, Interval inverse, Interval forward)
    {
        var left = a.Nominal;
        var right = b.Nominal;
        var nominal = new HomogeneousPoint3d(new(Mix(left.Numerator.X, right.Numerator.X),
            Mix(left.Numerator.Y, right.Numerator.Y), Mix(left.Numerator.Z, right.Numerator.Z)), Mix(left.Weight, right.Weight));
        var l = a.Bounds;
        var r = b.Bounds;
        return new(nominal, new(Bound(l.X, r.X), Bound(l.Y, r.Y), Bound(l.Z, r.Z), Bound(l.Weight, r.Weight)));

        double Mix(double x, double y) => (1 - fraction) * x + fraction * y;
        Interval Bound(Interval x, Interval y) => x.TightMultiply(inverse).TightAdd(y.TightMultiply(forward));
    }

    internal readonly record struct Control(HomogeneousPoint3d Nominal, RoundedSplineControl Bounds);
}
