// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's offset/construction/bernstein.rs.

namespace TedToolkit.Geometry;

/// <summary>A scalar tensor-product Bernstein polynomial on the unit parameter square.</summary>
public sealed partial class BernsteinSurfacePolynomial
{
    /// <summary>The maximum supported degree along either parameter axis.</summary>
    public const int MaximumDegree = 128;

    private static readonly double[][] BinomialRows = CreateBinomialRows();
    private readonly double[] _coefficients;

    /// <summary>Creates a polynomial from its Bernstein coefficients in U rows with V varying fastest.</summary>
    /// <param name="degreeU">The degree along U, from zero to <see cref="MaximumDegree"/>.</param>
    /// <param name="degreeV">The degree along V, from zero to <see cref="MaximumDegree"/>.</param>
    /// <param name="coefficients">The finite coefficients to copy.</param>
    /// <exception cref="ArgumentException">A degree, coefficient count or coefficient is invalid.</exception>
    public BernsteinSurfacePolynomial(int degreeU, int degreeV, ReadOnlySpan<double> coefficients)
    {
        ValidateDegree(degreeU, nameof(degreeU));
        ValidateDegree(degreeV, nameof(degreeV));
        if (coefficients.Length != (degreeU + 1) * (degreeV + 1))
            throw new ArgumentException("The coefficients must fill the degree grid.", nameof(coefficients));
        foreach (var value in coefficients)
            if (!double.IsFinite(value))
                throw new ArgumentException("Every coefficient must be finite.", nameof(coefficients));
        (DegreeU, DegreeV, _coefficients) = (degreeU, degreeV, coefficients.ToArray());
    }

    private BernsteinSurfacePolynomial(int degreeU, int degreeV, double[] result)
    {
        if (Array.Exists(result, value => !double.IsFinite(value)))
            throw new ArithmeticException("A Bernstein coefficient exceeded the finite range.");
        (DegreeU, DegreeV, _coefficients) = (degreeU, degreeV, result);
    }

    /// <summary>The polynomial's degree along U.</summary>
    public int DegreeU { get; }

    /// <summary>The polynomial's degree along V.</summary>
    public int DegreeV { get; }

    /// <summary>The coefficients with V varying fastest.</summary>
    public ReadOnlySpan<double> Coefficients => _coefficients;

    /// <summary>The minimum and maximum coefficients, which enclose the values over the unit square.</summary>
    public (double Minimum, double Maximum) CoefficientBounds => (_coefficients.Min(), _coefficients.Max());

    /// <summary>An upper bound on the absolute value over the unit square.</summary>
    public double MaximumAbsoluteCoefficient
    {
        get
        {
            var (minimum, maximum) = CoefficientBounds;
            return Math.Max(Math.Abs(minimum), Math.Abs(maximum));
        }
    }

    /// <summary>Creates a degree-zero polynomial with the specified finite value.</summary>
    public static BernsteinSurfacePolynomial Constant(double value) => new(0, 0, (ReadOnlySpan<double>)[value]);

    /// <summary>Evaluates the polynomial at U and V in the unit interval.</summary>
    public double Evaluate(double u, double v)
    {
        ValidateParameter(u, nameof(u));
        ValidateParameter(v, nameof(v));
        return EvaluateContinued(u, v);
    }

    internal double EvaluateContinued(double u, double v)
    {
        Span<double> column = stackalloc double[DegreeU + 1];
        Span<double> row = stackalloc double[DegreeV + 1];
        for (var i = 0; i < column.Length; i++)
        {
            _coefficients.AsSpan(i * row.Length, row.Length).CopyTo(row);
            column[i] = EvaluateLine(row, v);
        }
        return EvaluateLine(column, u);
    }

    /// <summary>Multiplies coefficients by a finite scalar.</summary>
    public BernsteinSurfacePolynomial Scale(double factor)
    {
        if (!double.IsFinite(factor))
            throw new ArgumentOutOfRangeException(nameof(factor));
        var result = new double[_coefficients.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = _coefficients[i] * factor;
        return new(DegreeU, DegreeV, result);
    }

    /// <summary>Forms the product with degrees equal to the sums of the factor degrees.</summary>
    /// <exception cref="ArgumentOutOfRangeException">A product degree exceeds <see cref="MaximumDegree"/>.</exception>
    public BernsteinSurfacePolynomial Multiply(BernsteinSurfacePolynomial other)
    {
        ArgumentNullException.ThrowIfNull(other);
        var degreeU = DegreeU + other.DegreeU;
        var degreeV = DegreeV + other.DegreeV;
        if (degreeU > MaximumDegree || degreeV > MaximumDegree)
            throw new ArgumentOutOfRangeException(nameof(other), "A product degree exceeds the supported maximum.");

        var width = degreeV + 1;
        var result = new double[(degreeU + 1) * width];
        var leftU = BinomialRows[DegreeU];
        var leftV = BinomialRows[DegreeV];
        var rightU = BinomialRows[other.DegreeU];
        var rightV = BinomialRows[other.DegreeV];
        // Bernstein2::mul accumulates binomial-scaled coefficients before dividing by the output weights.
        for (var i = 0; i < leftU.Length; i++)
        for (var j = 0; j < leftV.Length; j++)
        {
            var x = this[i, j] * leftU[i] * leftV[j];
            for (var k = 0; k < rightU.Length; k++)
            {
                var row = (i + k) * width;
                for (var l = 0; l < rightV.Length; l++)
                {
                    var y = other[k, l] * rightU[k] * rightV[l];
                    result[row + j + l] += x * y;
                }
            }
        }
        var outputU = BinomialRows[degreeU];
        var outputV = BinomialRows[degreeV];
        for (var i = 0; i < outputU.Length; i++)
        for (var j = 0; j < outputV.Length; j++)
            result[i * width + j] /= outputU[i] * outputV[j];
        return new(degreeU, degreeV, result);
    }

    private static double[][] CreateBinomialRows()
    {
        var rows = new double[MaximumDegree + 1][];
        rows[0] = [1d];
        for (var n = 1; n < rows.Length; n++)
        {
            var previous = rows[n - 1];
            var row = new double[n + 1];
            row[0] = row[n] = 1;
            for (var k = 1; k < n; k++)
                row[k] = previous[k - 1] + previous[k];
            rows[n] = row;
        }
        return rows;
    }

    /// <summary>Represents the same polynomial at greater or equal degrees.</summary>
    public BernsteinSurfacePolynomial ElevateDegree(int degreeU, int degreeV)
    {
        ValidateDegree(degreeU, nameof(degreeU));
        ValidateDegree(degreeV, nameof(degreeV));
        if (degreeU < DegreeU)
            throw new ArgumentOutOfRangeException(nameof(degreeU));
        if (degreeV < DegreeV)
            throw new ArgumentOutOfRangeException(nameof(degreeV));
        if (degreeU == DegreeU && degreeV == DegreeV)
            return this;
        var ones = new double[(degreeU - DegreeU + 1) * (degreeV - DegreeV + 1)];
        Array.Fill(ones, 1);
        return Multiply(new(degreeU - DegreeU, degreeV - DegreeV, ones));
    }

    /// <summary>Adds a scaled polynomial after elevating both operands to common degrees.</summary>
    public BernsteinSurfacePolynomial AddScaled(BernsteinSurfacePolynomial other, double factor)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (!double.IsFinite(factor))
            throw new ArgumentOutOfRangeException(nameof(factor));
        var u = Math.Max(DegreeU, other.DegreeU);
        var v = Math.Max(DegreeV, other.DegreeV);
        var first = ElevateDegree(u, v)._coefficients;
        var second = other.ElevateDegree(u, v)._coefficients;
        var result = new double[first.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = first[i] + factor * second[i];
        return new(u, v, result);
    }

    /// <summary>Adds two polynomials.</summary>
    public BernsteinSurfacePolynomial Add(BernsteinSurfacePolynomial other) => AddScaled(other, 1);

    /// <summary>Subtracts the supplied polynomial.</summary>
    public BernsteinSurfacePolynomial Subtract(BernsteinSurfacePolynomial other) => AddScaled(other, -1);

    /// <summary>Forms the first partial derivative along U or V.</summary>
    public BernsteinSurfacePolynomial Differentiate(SurfaceParameterAxis axis)
    {
        var alongU = ReadAxis(axis);
        var degree = alongU ? DegreeU : DegreeV;
        var u = alongU ? Math.Max(0, DegreeU - 1) : DegreeU;
        var v = alongU ? DegreeV : Math.Max(0, DegreeV - 1);
        var result = new double[(u + 1) * (v + 1)];
        if (degree > 0)
        {
            var stride = alongU ? DegreeV + 1 : 1;
            for (var i = 0; i <= u; i++)
            for (var j = 0; j <= v; j++)
            {
                var k = i * (DegreeV + 1) + j;
                result[i * (v + 1) + j] = degree * (_coefficients[k + stride] - _coefficients[k]);
            }
        }
        return new(u, v, result);
    }

    /// <summary>Splits one parameter at a unit-interval value and remaps each piece to the unit square.</summary>
    public (BernsteinSurfacePolynomial Before, BernsteinSurfacePolynomial After) Split(SurfaceParameterAxis axis, double parameter)
    {
        ValidateParameter(parameter, nameof(parameter));
        return SplitContinued(axis, parameter);
    }

    private (BernsteinSurfacePolynomial Before, BernsteinSurfacePolynomial After) SplitContinued(SurfaceParameterAxis axis, double parameter)
    {
        var alongU = ReadAxis(axis);
        var stride = alongU ? DegreeV + 1 : 1;
        var lineCount = alongU ? DegreeV + 1 : DegreeU + 1;
        var width = alongU ? DegreeU + 1 : DegreeV + 1;
        var before = new double[_coefficients.Length];
        var after = new double[_coefficients.Length];
        Span<double> line = stackalloc double[width];
        for (var i = 0; i < lineCount; i++)
        {
            var start = alongU ? i : i * width;
            for (var j = 0; j < width; j++)
                line[j] = _coefficients[start + j * stride];
            for (var remaining = width; remaining > 0; remaining--)
            {
                before[start + (width - remaining) * stride] = line[0];
                after[start + (remaining - 1) * stride] = line[remaining - 1];
                ReduceLine(line[..remaining], parameter);
            }
        }
        return (new(DegreeU, DegreeV, before), new(DegreeU, DegreeV, after));
    }

    /// <summary>Remaps a subrectangle of the unit square to the whole unit square.</summary>
    public BernsteinSurfacePolynomial Restrict(ParameterInterval u, ParameterInterval v) =>
        RestrictAxis(SurfaceParameterAxis.U, u).RestrictAxis(SurfaceParameterAxis.V, v);

    internal BernsteinSurfacePolynomial ExtendUnitSquare(double extension) =>
        ExtendAxis(SurfaceParameterAxis.U, extension).ExtendAxis(SurfaceParameterAxis.V, extension);

    // Blossom directly to the new bounds so a small window outside the square keeps its conditioning.
    internal BernsteinSurfacePolynomial RestrictContinued(Bounds2d window) =>
        RemapAxis(SurfaceParameterAxis.U, window.U).RemapAxis(SurfaceParameterAxis.V, window.V);

    private BernsteinSurfacePolynomial RemapAxis(SurfaceParameterAxis axis, ParameterInterval range)
    {
        if (range.Min == 0 && range.Max == 1)
            return this;
        var alongU = ReadAxis(axis);
        var stride = alongU ? DegreeV + 1 : 1;
        var lineCount = alongU ? DegreeV + 1 : DegreeU + 1;
        var degree = alongU ? DegreeU : DegreeV;
        var result = new double[_coefficients.Length];
        Span<double> line = stackalloc double[degree + 1];
        Span<double> work = stackalloc double[degree + 1];
        for (var j = 0; j < lineCount; j++)
        {
            var start = alongU ? j : j * line.Length;
            for (var i = 0; i <= degree; i++)
                line[i] = _coefficients[start + i * stride];
            for (var i = 0; i <= degree; i++)
            {
                line.CopyTo(work);
                for (var k = 0; k < degree; k++)
                    ReduceLine(work[..(degree + 1 - k)], k < degree - i ? range.Min : range.Max);
                result[start + i * stride] = work[0];
            }
        }
        return new(DegreeU, DegreeV, result);
    }

    private double this[int i, int j] => _coefficients[i * (DegreeV + 1) + j];

    private BernsteinSurfacePolynomial RestrictAxis(SurfaceParameterAxis axis, ParameterInterval range)
    {
        if (!(range.Min >= 0 && range.Min <= range.Max && range.Max <= 1))
            throw new ArgumentOutOfRangeException(nameof(range));
        var tail = range.Min > 0 ? Split(axis, range.Min).After : this;
        return range.Max < 1 ? tail.Split(axis, (range.Max - range.Min) / (1 - range.Min)).Before : tail;
    }

    private BernsteinSurfacePolynomial ExtendAxis(SurfaceParameterAxis axis, double extension)
    {
        var high = 1 + extension;
        return SplitContinued(axis, high).Before.SplitContinued(axis, -extension / high).After;
    }

    internal static double EvaluateLine(Span<double> line, double parameter)
    {
        for (var count = line.Length; count > 1; count--)
            ReduceLine(line[..count], parameter);
        return line[0];
    }

    private static void ReduceLine(Span<double> line, double parameter)
    {
        var complement = 1 - parameter;
        for (var i = 0; i + 1 < line.Length; i++)
            line[i] = complement * line[i] + parameter * line[i + 1];
    }

    private static bool ReadAxis(SurfaceParameterAxis axis) => axis switch
    {
        SurfaceParameterAxis.U => true,
        SurfaceParameterAxis.V => false,
        _ => throw new ArgumentOutOfRangeException(nameof(axis)),
    };

    private static void ValidateParameter(double value, string name)
    {
        if (!(value >= 0 && value <= 1))
            throw new ArgumentOutOfRangeException(name);
    }

    private static void ValidateDegree(int value, string name)
    {
        if (value is < 0 or > MaximumDegree)
            throw new ArgumentOutOfRangeException(name);
    }
}
