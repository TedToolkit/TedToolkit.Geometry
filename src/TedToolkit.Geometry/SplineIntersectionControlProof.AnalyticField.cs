// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic field composition in SolidCore's solidcore-ssi/src/patches/field.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class SplineIntersectionControlProof
{
    private const long MaximumAnalyticFieldProducts = 16_000_000;

    internal SplineFieldSourceProof ReadRadialFieldProof(AnalyticImplicitSupport equation, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var baseCount = (long)(_degreeU + 1) * (_degreeV + 1);
        var squaredCount = (long)(2 * _degreeU + 1) * (2 * _degreeV + 1);
        var productWork = equation.Kind switch
        {
            AnalyticImplicitKind.Cylinder or AnalyticImplicitKind.Cone => 3 * baseCount * baseCount,
            AnalyticImplicitKind.Sphere => 4 * baseCount * baseCount,
            AnalyticImplicitKind.Torus => 5 * baseCount * baseCount + 2 * squaredCount * squaredCount,
            _ => 0,
        };
        if (productWork <= 0 || productWork > MaximumAnalyticFieldProducts)
            return default;

        var frame = equation.Frame;
        var origin = new RoundedVector3d(DirectedDifference(_origin.X, frame.Origin.X),
            DirectedDifference(_origin.Y, frame.Origin.Y), DirectedDifference(_origin.Z, frame.Origin.Z));
        var x = new Interval[_controls.Length];
        var y = new Interval[_controls.Length];
        var z = new Interval[_controls.Length];
        var radius = new Interval[_controls.Length];
        Interval[] minor = equation.Kind == AnalyticImplicitKind.Torus ? new Interval[_controls.Length] : [];
        var length = equation.Kind == AnalyticImplicitKind.Torus
            ? ((Interval)equation.Radius).TightAdd(equation.MinorRadius) : (Interval)Math.Abs(equation.Radius);
        var scaleLower = 0d;
        var scaleUpper = 0d;
        for (var i = 0; i < _controls.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var control = _controls[i];
            (x[i], y[i], z[i]) = ReadLocalFieldPoint(control, origin, frame);
            var radialLength = length.TightMultiply(control.Weight);
            if (!x[i].IsFinite || !y[i].IsFinite || !z[i].IsFinite || !radialLength.IsFinite)
                return default;
            scaleLower = Math.Max(scaleLower, Math.Max(MinimumMagnitude(radialLength),
                Math.Max(MinimumMagnitude(x[i]), Math.Max(MinimumMagnitude(y[i]), MinimumMagnitude(z[i])))));
            scaleUpper = Math.Max(scaleUpper, Math.Max(radialLength.Magnitude,
                Math.Max(x[i].Magnitude, Math.Max(y[i].Magnitude, z[i].Magnitude))));
            radius[i] = control.Weight.TightMultiply(equation.Radius);
            if (minor.Length != 0)
                minor[i] = control.Weight.TightMultiply(equation.MinorRadius);
        }
        if (!(scaleUpper > 0 && double.IsFinite(scaleUpper)))
            return default;

        // Homogeneous scaling leaves the roots and the native relative coefficient
        // thresholds unchanged. Enclose the fields divided by m^2 or m^4, with m the
        // positive upper bound on the largest source term, before any products.
        // Keep the exact factor x−r before normalizing. On an axis-aligned
        // cylinder generator this factor vanishes on the entire shared edge.
        // Subtracting two independently rounded Bernstein squares loses it.
        FieldTensor? delta = null;
        if (equation.Kind == AnalyticImplicitKind.Cylinder)
        {
            var difference = new Interval[x.Length];
            for (var i = 0; i < difference.Length; i++)
                difference[i] = x[i].TightSubtract(radius[i]);
            delta = Normalize(difference);
        }
        var lx = Normalize(x);
        var ly = Normalize(y);
        var lz = Normalize(z);
        var r = Normalize(radius);
        var radial = (delta?.Product(lx.Add(r)) ?? lx.Square()).Add(ly.Square());
        var polynomial = equation.Kind switch
        {
            AnalyticImplicitKind.Cylinder => radial,
            AnalyticImplicitKind.Sphere => radial.Add(lz.Square()).Subtract(r.Square()),
            AnalyticImplicitKind.Cone => radial.Subtract(r.Add(lz.Scale(equation.Slope)).Square()),
            AnalyticImplicitKind.Torus => Torus(),
            _ => throw new InvalidOperationException(),
        };

        var lower = double.PositiveInfinity;
        var upper = double.NegativeInfinity;
        foreach (var coefficient in polynomial.Coefficients)
        {
            if (!coefficient.IsFinite)
                return default;
            lower = Math.Min(lower, coefficient.Low);
            upper = Math.Max(upper, coefficient.High);
        }

        var scaleRatio = ((Interval)scaleLower).TightDivide(scaleUpper);
        var power = equation.Kind == AnalyticImplicitKind.Torus ? 4 : 2;
        var on = (Interval)1e-9;
        for (var i = 0; i < power; i++)
            on = on.TightMultiply(scaleRatio);
        // The source's term scale divided by m is at most one. Prove coincidence
        // with its lower bound and separation with its upper bound.
        var relation = scaleLower > 0 && Math.Max(Math.Abs(lower), Math.Abs(upper)) <= on.Low
            ? SplineImplicitFieldRelation.OnSurface
            : lower > 1e-12 || upper < -1e-12 ? SplineImplicitFieldRelation.Separated : SplineImplicitFieldRelation.Unresolved;
        return new(relation, lower > 0 || upper < 0,
            new FieldZeroProof(polynomial.DegreeU, polynomial.DegreeV, polynomial.Coefficients));

        FieldTensor Normalize(Interval[] values)
        {
            for (var i = 0; i < values.Length; i++)
                values[i] = values[i].TightDivide(scaleUpper);
            return new(_degreeU, _degreeV, values, cancellationToken);
        }

        FieldTensor Torus()
        {
            var majorSquared = r.Square();
            var crossSection = radial.Add(lz.Square()).Add(majorSquared).Subtract(Normalize(minor).Square());
            return crossSection.Square().Subtract(majorSquared.Product(radial).Scale(4));
        }
    }

    private static (Interval X, Interval Y, Interval Z) ReadLocalFieldPoint(RoundedSplineControl control,
        RoundedVector3d origin, Frame3d frame)
    {
        var local = new RoundedVector3d(Shift(control.X, origin.X), Shift(control.Y, origin.Y), Shift(control.Z, origin.Z));
        return (Dot(local, frame.XAxis), Dot(local, frame.YAxis), Dot(local, frame.ZAxis));

        Interval Shift(Interval coordinate, Interval offset)
        {
            var scaled = offset.TightMultiply(control.Weight);
            return coordinate.Low == coordinate.High && scaled.Low == scaled.High
                ? Sum(coordinate.Low, scaled.Low)
                : coordinate.TightAdd(scaled);
        }
    }

    private static double MinimumMagnitude(Interval value) =>
        value.Low > 0 ? value.Low : value.High < 0 ? -value.High : 0;

    private sealed record FieldTensor(int DegreeU, int DegreeV, Interval[] Coefficients,
        CancellationToken CancellationToken)
    {
        internal FieldTensor Square() => Product(this);

        internal FieldTensor Add(FieldTensor other) => Combine(other, subtract: false);

        internal FieldTensor Subtract(FieldTensor other) => Combine(other, subtract: true);

        private FieldTensor Combine(FieldTensor other, bool subtract)
        {
            var result = new Interval[Coefficients.Length];
            for (var i = 0; i < result.Length; i++)
                result[i] = subtract ? Coefficients[i].TightSubtract(other.Coefficients[i])
                    : Coefficients[i].TightAdd(other.Coefficients[i]);
            return new(DegreeU, DegreeV, result, CancellationToken);
        }

        internal FieldTensor Scale(double scale)
        {
            var values = new Interval[Coefficients.Length];
            for (var i = 0; i < values.Length; i++)
                values[i] = Coefficients[i].TightMultiply(scale);
            return new(DegreeU, DegreeV, values, CancellationToken);
        }

        internal FieldTensor Product(FieldTensor other)
        {
            var degreeU = DegreeU + other.DegreeU;
            var degreeV = DegreeV + other.DegreeV;
            var result = new Interval[(degreeU + 1) * (degreeV + 1)];
            var weightsU = ReadProductWeights(DegreeU, other.DegreeU);
            var weightsV = ReadProductWeights(DegreeV, other.DegreeV);
            for (var u = 0; u <= degreeU; u++)
            for (var v = 0; v <= degreeV; v++)
            {
                CancellationToken.ThrowIfCancellationRequested();
                var (firstU, wu) = weightsU[u];
                var (firstV, wv) = weightsV[v];
                Interval value = default;
                for (var i = 0; i < wu.Length; i++)
                for (var j = 0; j < wv.Length; j++)
                {
                    var au = firstU + i;
                    var av = firstV + j;
                    var a = Coefficients[au * (DegreeV + 1) + av];
                    var b = other.Coefficients[(u - au) * (other.DegreeV + 1) + v - av];
                    var product = a.TightMultiply(b).TightMultiply(wu[i]).TightMultiply(wv[j]);
                    value = value.TightAdd(product);
                }
                result[u * (degreeV + 1) + v] = value;
            }
            return new(degreeU, degreeV, result, CancellationToken);
        }

        private static ProductWeights[] ReadProductWeights(int firstDegree, int secondDegree)
        {
            var result = new ProductWeights[firstDegree + secondDegree + 1];
            for (var i = 0; i < result.Length; i++)
            {
                var count = Math.Min(firstDegree, i) - Math.Max(0, i - secondDegree) + 1;
                var weights = new Interval[count];
                var first = RoundedBernstein.FillProductWeights(firstDegree, secondDegree, i, weights, out _);
                result[i] = new(first, weights);
            }
            return result;
        }

        private readonly record struct ProductWeights(int First, Interval[] Weights);
    }
}
