// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tensor-product offset forms of SolidCore's offset/construction/bernstein.rs with outward rounding.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class OffsetPolynomial(int degreeU, int degreeV, Coefficient[] coefficients)
    {
        private int DegreeU => degreeU;
        private int DegreeV => degreeV;
        private ReadOnlySpan<Coefficient> Coefficients => coefficients;

        private void SetCoefficient(int index, Coefficient value) => coefficients[index] = value;

        internal static OffsetPolynomial Constant(Interval value) => new(0, 0, [new(value)]);

        internal Interval Bounds
        {
            get
            {
                var range = coefficients[0].Value;
                for (var i = 1; i < coefficients.Length; i++)
                    range = range.Hull(coefficients[i].Value);
                return range;
            }
        }

        internal bool HasProvedNegativeCoefficient => Array.Exists(coefficients, coefficient => coefficient.Value.High < 0);

        internal OffsetPolynomial Restrict(Bounds2d source, Bounds2d domain) =>
            RestrictAxis(source.U, domain.U, alongU: true).RestrictAxis(source.V, domain.V, alongU: false);

        private OffsetPolynomial RestrictAxis(ParameterInterval source, ParameterInterval domain, bool alongU)
        {
            var degree = alongU ? degreeU : degreeV;
            if (degree == 0 || source == domain)
                return this;
            Span<double> knots = stackalloc double[2 * (degree + 1)];
            knots[..(degree + 1)].Fill(source.Min);
            knots[(degree + 1)..].Fill(source.Max);
            return new(degreeU, degreeV,
                ExtractAxis(coefficients, degreeU + 1, degreeV + 1, 0, knots, domain.Min, domain.Max, alongU));
        }

        internal Interval AtMiddle()
        {
            Span<Interval> alongU = stackalloc Interval[degreeU + 1];
            Span<Interval> alongV = stackalloc Interval[degreeV + 1];
            for (var i = 0; i <= degreeU; i++)
            {
                for (var j = 0; j <= degreeV; j++)
                    alongV[j] = coefficients[i * (degreeV + 1) + j].Value;
                alongU[i] = Reduce(alongV);
            }
            return Reduce(alongU);

            static Interval Reduce(Span<Interval> values)
            {
                for (var n = values.Length - 1; n > 0; n--)
                for (var i = 0; i < n; i++)
                    values[i] = Interval.InterpolateConvex(values[i], values[i + 1], .5);
                return values[0];
            }
        }

        internal Interval AtCorner(bool upperU, bool upperV) =>
            coefficients[(upperU ? degreeU * (degreeV + 1) : 0) + (upperV ? degreeV : 0)].Value;

        internal OffsetPolynomial Scale(Interval scale) =>
            new(degreeU, degreeV, Array.ConvertAll(coefficients, c => new Coefficient(c.Value.TightMultiply(scale))));

        internal OffsetPolynomial Multiply(OffsetPolynomial other)
        {
            if (degreeU == 0 && degreeV == 0)
                return other.Scale(coefficients[0].Value);
            if (other.DegreeU == 0 && other.DegreeV == 0)
                return Scale(other.Coefficients[0].Value);
            var u = degreeU + other.DegreeU;
            var v = degreeV + other.DegreeV;
            var result = new Coefficient[(u + 1) * (v + 1)];
            Span<Interval> wu = stackalloc Interval[Math.Min(degreeU, other.DegreeU) + 1];
            // The V product weights depend only on the output V coefficient, so each U row
            // uses exactly the same outward-rounded weights. Retain the existing sum order.
            var vWeightWidth = Math.Min(degreeV, other.DegreeV) + 1;
            var vWeightCount = (v + 1) * vWeightWidth;
            Span<Interval> wv = vWeightCount <= 1024 ? stackalloc Interval[vWeightCount] : new Interval[vWeightCount];
            Span<int> firstVs = stackalloc int[v + 1];
            Span<int> countsV = stackalloc int[v + 1];
            for (var j = 0; j <= v; j++)
                firstVs[j] = RoundedBernstein.FillProductWeights(degreeV, other.DegreeV, j,
                    wv.Slice(j * vWeightWidth, vWeightWidth), out countsV[j]);
            for (var i = 0; i <= u; i++)
            {
                var firstU = RoundedBernstein.FillProductWeights(degreeU, other.DegreeU, i, wu, out var nu);
                for (var j = 0; j <= v; j++)
                {
                    var firstV = firstVs[j];
                    var nv = countsV[j];
                    var weightsV = wv.Slice(j * vWeightWidth, nv);
                    Interval sum = default;
                    for (var a = 0; a < nu; a++)
                    for (var b = 0; b < nv; b++)
                    {
                        var k = firstU + a;
                        var l = firstV + b;
                        var x = coefficients[k * (degreeV + 1) + l].Value;
                        var y = other.Coefficients[(i - k) * (other.DegreeV + 1) + j - l].Value;
                        sum = sum.TightAdd(x.TightMultiply(y).TightMultiply(wu[a]).TightMultiply(weightsV[b]));
                    }
                    result[i * (v + 1) + j] = new(sum);
                }
            }
            return new(u, v, result);
        }

        internal OffsetPolynomial Add(OffsetPolynomial other, Interval factor)
        {
            var u = Math.Max(degreeU, other.DegreeU);
            var v = Math.Max(degreeV, other.DegreeV);
            var first = Elevate(u, v).Coefficients;
            var second = other.Elevate(u, v).Coefficients;
            var result = new Coefficient[first.Length];
            for (var i = 0; i < result.Length; i++)
                result[i] = new(first[i].Value.TightAdd(second[i].Value.TightMultiply(factor)));
            return new(u, v, result);
        }

        private OffsetPolynomial Elevate(int u, int v)
        {
            if (u == degreeU && v == degreeV)
                return this;
            var factor = new Coefficient[(u - degreeU + 1) * (v - degreeV + 1)];
            Array.Fill(factor, new Coefficient(1));
            return Multiply(new(u - degreeU, v - degreeV, factor));
        }

        internal OffsetPolynomial Differentiate(bool alongU)
        {
            var degree = alongU ? degreeU : degreeV;
            if (degree == 0)
                return Constant(default);
            var u = degreeU - (alongU ? 1 : 0);
            var v = degreeV - (alongU ? 0 : 1);
            var stride = alongU ? degreeV + 1 : 1;
            var result = new Coefficient[(u + 1) * (v + 1)];
            for (var i = 0; i <= u; i++)
            for (var j = 0; j <= v; j++)
            {
                var source = i * (degreeV + 1) + j;
                result[i * (v + 1) + j] = new(coefficients[source + stride].Value
                    .TightSubtract(coefficients[source].Value).TightMultiply(degree));
            }
            return new(u, v, result);
        }

        internal (OffsetPolynomial Before, OffsetPolynomial After) Split(bool alongU)
        {
            var (a, b) = BisectControlGrid(coefficients, degreeU, degreeV, alongU);
            return (new(degreeU, degreeV, a), new(degreeU, degreeV, b));
        }

        internal OffsetPolynomial Edge(bool alongU, bool upper)
        {
            var count = (alongU ? degreeV : degreeU) + 1;
            var stride = alongU ? 1 : degreeV + 1;
            var start = upper ? (alongU ? degreeU * (degreeV + 1) : degreeV) : 0;
            var result = new Coefficient[count];
            for (var i = 0; i < count; i++)
                result[i] = coefficients[start + i * stride];
            return new(alongU ? 0 : degreeU, alongU ? degreeV : 0, result);
        }
    }

    private readonly record struct OffsetPolynomialVector(OffsetPolynomial X, OffsetPolynomial Y, OffsetPolynomial Z)
    {
        internal RoundedVector3d Bounds => new(X.Bounds, Y.Bounds, Z.Bounds);

        internal OffsetPolynomialVector Differentiate(bool alongU) =>
            new(X.Differentiate(alongU), Y.Differentiate(alongU), Z.Differentiate(alongU));

        internal OffsetPolynomialVector Multiply(OffsetPolynomial scale) =>
            new(X.Multiply(scale), Y.Multiply(scale), Z.Multiply(scale));

        internal OffsetPolynomialVector Subtract(OffsetPolynomialVector other) =>
            new(X.Add(other.X, -1), Y.Add(other.Y, -1), Z.Add(other.Z, -1));

        internal OffsetPolynomial Dot(OffsetPolynomialVector other) =>
            X.Multiply(other.X).Add(Y.Multiply(other.Y), 1).Add(Z.Multiply(other.Z), 1);

        internal OffsetPolynomial Dot(Vector3d direction) =>
            X.Scale(direction.X).Add(Y.Scale(direction.Y), 1).Add(Z.Scale(direction.Z), 1);

        internal RoundedVector3d AtMiddle() => new(X.AtMiddle(), Y.AtMiddle(), Z.AtMiddle());

        internal OffsetPolynomialVector Restrict(Bounds2d source, Bounds2d domain) =>
            new(X.Restrict(source, domain), Y.Restrict(source, domain), Z.Restrict(source, domain));

        internal OffsetPolynomialVector Cross(OffsetPolynomialVector other) =>
            new(Y.Multiply(other.Z).Add(Z.Multiply(other.Y), -1),
                Z.Multiply(other.X).Add(X.Multiply(other.Z), -1),
                X.Multiply(other.Y).Add(Y.Multiply(other.X), -1));

        internal OffsetPolynomialVector Edge(bool alongU, bool upper) =>
            new(X.Edge(alongU, upper), Y.Edge(alongU, upper), Z.Edge(alongU, upper));

        internal (OffsetPolynomialVector Before, OffsetPolynomialVector After) Split(bool alongU)
        {
            var (x0, x1) = X.Split(alongU);
            var (y0, y1) = Y.Split(alongU);
            var (z0, z1) = Z.Split(alongU);
            return (new(x0, y0, z0), new(x1, y1, z1));
        }
    }

    private readonly record struct OffsetPolynomialPatch(OffsetPolynomialVector Numerator, OffsetPolynomial? Weight)
    {
        internal static OffsetPolynomialPatch Read(RoundedSplineControl[] controls, int u, int v, bool rational) =>
            new(new(new(u, v, Array.ConvertAll(controls, c => new Coefficient(c.X))),
                    new(u, v, Array.ConvertAll(controls, c => new Coefficient(c.Y))),
                    new(u, v, Array.ConvertAll(controls, c => new Coefficient(c.Z)))),
                rational ? new(u, v, Array.ConvertAll(controls, c => new Coefficient(c.Weight))) : null);

        internal (OffsetPolynomialVector U, OffsetPolynomialVector V, OffsetPolynomialVector Normal) ReadTangents()
        {
            var u = Numerator.Differentiate(alongU: true);
            var v = Numerator.Differentiate(alongU: false);
            var normal = ReadReducedNormal(u, v);
            if (Weight is not { } weight)
                return (u, v, normal);
            var wu = weight.Differentiate(alongU: true);
            var wv = weight.Differentiate(alongU: false);
            return (u.Multiply(weight).Subtract(Numerator.Multiply(wu)),
                v.Multiply(weight).Subtract(Numerator.Multiply(wv)), normal);
        }

        internal OffsetPolynomialVector ReadReducedNormal() =>
            ReadReducedNormal(Numerator.Differentiate(alongU: true), Numerator.Differentiate(alongU: false));

        private OffsetPolynomialVector ReadReducedNormal(OffsetPolynomialVector u, OffsetPolynomialVector v)
        {
            var cross = u.Cross(v);
            if (Weight is not { } weight)
                return cross;
            // Remove the common positive weight from the homogeneous normal before forming its powers.
            return cross.Multiply(weight).Subtract(u.Cross(Numerator).Multiply(weight.Differentiate(alongU: false)))
                .Subtract(Numerator.Cross(v).Multiply(weight.Differentiate(alongU: true)));
        }
    }
}
