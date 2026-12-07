// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts TensorBasis in SolidCore's geom/form_fill/basis.rs.

namespace TedToolkit.Geometry;

/// <summary>A coefficient of a tensor basis derivative at a control identity.</summary>
/// <param name="UIndex">The control index in U.</param>
/// <param name="VIndex">The control index in V.</param>
/// <param name="Coefficient">The basis value or derivative at the requested parameter.</param>
public readonly record struct TensorBasisTerm(int UIndex, int VIndex, double Coefficient);

/// <summary>A clamped tensor basis with immutable positive weights for guided spline fitting.</summary>
public sealed class RationalTensorBasis
{
    /// <summary>The greatest supported total derivative order.</summary>
    public const int MaximumDerivativeOrder = 5;

    private const int MaximumRowLength = (SplineSpace.MaximumDegree + 1) * (SplineSpace.MaximumDegree + 1);
    private readonly double[] _weights;

    /// <summary>Creates a basis using clamped spaces and a fixed rectangular weight net.</summary>
    /// <param name="u">The first spline space.</param>
    /// <param name="v">The second spline space.</param>
    /// <param name="weights">One positive finite weight per control, with V varying fastest.</param>
    /// <exception cref="ArgumentException">The weight count, dimensions or values are invalid.</exception>
    public RationalTensorBasis(SplineSpace u, SplineSpace v, ReadOnlySpan<double> weights)
    {
        ArgumentNullException.ThrowIfNull(u);
        ArgumentNullException.ThrowIfNull(v);
        var count = u.ControlCount * v.ControlCount;
        if (count > FormFill.MaximumControls || weights.Length != count)
            throw new ArgumentException("The weight net must match the bounded tensor spaces.", nameof(weights));
        foreach (var weight in weights)
        {
            if (!(weight > 0 && double.IsFinite(weight)))
                throw new ArgumentException("Every tensor weight must be finite and positive.", nameof(weights));
            IsRational |= weight != 1;
        }
        U = u;
        V = v;
        _weights = weights.ToArray();
    }

    /// <summary>Gets the U spline space.</summary>
    public SplineSpace U { get; }

    /// <summary>Gets the V spline space.</summary>
    public SplineSpace V { get; }

    /// <summary>Gets whether a retained weight differs from one.</summary>
    public bool IsRational { get; }

    /// <summary>Gets the number of local terms in a derivative row.</summary>
    public int RowLength => (U.Degree + 1) * (V.Degree + 1);

    /// <summary>Looks up a retained weight at a pair of control indices.</summary>
    public bool TryGetWeight(int uIndex, int vIndex, out double weight)
    {
        weight = 0;
        if ((uint)uIndex >= (uint)U.ControlCount || (uint)vIndex >= (uint)V.ControlCount)
            return false;
        weight = _weights[uIndex * V.ControlCount + vIndex];
        return true;
    }

    /// <summary>Returns the active terms of a tensor derivative, with U index changing fastest within the row.</summary>
    /// <inheritdoc cref="WriteRow" path="/exception"/>
    public TensorBasisTerm[] EvaluateRow(Point2d parameter, int orderU = 0, int orderV = 0,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        var row = new TensorBasisTerm[RowLength];
        WriteRow(parameter, orderU, orderV, row, sideU, sideV);
        return row;
    }

    /// <summary>Writes the active terms in a caller-provided buffer.</summary>
    /// <param name="parameter">A finite UV pair, clamped to the two active domains.</param>
    /// <param name="orderU">The derivative order in U.</param>
    /// <param name="orderV">The derivative order in V. Total order is at most five.</param>
    /// <param name="destination">Room for <see cref="RowLength"/> terms, with U index changing fastest.</param>
    /// <param name="sideU">The limit at a knot in U.</param>
    /// <param name="sideV">The limit at a knot in V.</param>
    /// <exception cref="ArgumentException">The parameter, derivative order, side or buffer is invalid.</exception>
    /// <exception cref="ArithmeticException">A required axis or rational derivative is nonfinite, or the evaluated weight vanishes.</exception>
    public void WriteRow(Point2d parameter, int orderU, int orderV, Span<TensorBasisTerm> destination,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(orderU);
        if (orderU > MaximumDerivativeOrder)
            throw new ArgumentOutOfRangeException(nameof(orderU));
        ArgumentOutOfRangeException.ThrowIfNegative(orderV);
        if (orderV > MaximumDerivativeOrder - orderU)
            throw new ArgumentOutOfRangeException(nameof(orderV));
        if (destination.Length < RowLength)
            throw new ArgumentException("Provide room for every active tensor term.", nameof(destination));

        var width = U.Degree + 1;
        var height = V.Degree + 1;
        if (!IsRational)
        {
            Span<double> bu = stackalloc double[width], bv = stackalloc double[height];
            var uIndex = U.EvaluateBasis(parameter.X, orderU, bu, sideU);
            var vIndex = V.EvaluateBasis(parameter.Y, orderV, bv, sideV);
            for (var j = 0; j < height; j++)
            for (var i = 0; i < width; i++)
                destination[j * width + i] = new(uIndex + i, vIndex + j, bu[i] * bv[j]);
            return;
        }

        Span<double> u = stackalloc double[(orderU + 1) * width];
        Span<double> v = stackalloc double[(orderV + 1) * height];
        var firstU = ReadAxis(U, parameter.X, sideU, orderU, u);
        var firstV = ReadAxis(V, parameter.Y, sideV, orderV, v);
        var stride = orderV + 1;
        Span<double> denominator = stackalloc double[(orderU + 1) * stride];
        denominator.Clear();
        for (var b = 0; b < height; b++)
        for (var a = 0; a < width; a++)
        {
            var weight = _weights[(firstU + a) * V.ControlCount + firstV + b];
            for (var k = 0; k <= orderU; k++)
            for (var l = 0; l <= orderV; l++)
                denominator[k * stride + l] += weight * u[k * width + a] * v[l * height + b];
        }

        if (!(denominator[0] > 0 && double.IsFinite(denominator[0])))
            throw new ArithmeticException("The evaluated tensor weight is outside the positive finite range.");
        Span<double> quotient = stackalloc double[denominator.Length];
        for (var b = 0; b < height; b++)
        for (var a = 0; a < width; a++)
        {
            var weight = _weights[(firstU + a) * V.ControlCount + firstV + b];
            for (var k = 0; k <= orderU; k++)
            for (var l = 0; l <= orderV; l++)
            {
                var value = weight * u[k * width + a] * v[l * height + b];
                for (var i = 0; i <= k; i++)
                for (var j = 0; j <= l; j++)
                    if (i != 0 || j != 0)
                        value -= (double)RoundedBernstein.Binomial(k, i) * RoundedBernstein.Binomial(l, j) *
                            denominator[i * stride + j] * quotient[(k - i) * stride + l - j];
                quotient[k * stride + l] = value / denominator[0];
            }
            var coefficient = quotient[^1];
            if (!double.IsFinite(coefficient))
                throw new ArithmeticException("The rational basis derivative is nonfinite.");
            destination[b * width + a] = new(firstU + a, firstV + b, coefficient);
        }
    }

    /// <summary>Applies a basis row to a Cartesian control net with V varying fastest.</summary>
    /// <exception cref="ArgumentException">The net length, row size or a supplied term is invalid.</exception>
    /// <exception cref="ArithmeticException">The resulting vector is nonfinite.</exception>
    public Vector3d Apply(ReadOnlySpan<Point3d> points, ReadOnlySpan<TensorBasisTerm> row)
    {
        if (points.Length != _weights.Length)
            throw new ArgumentException("The control net must match the fixed weights.", nameof(points));
        if (row.Length > MaximumRowLength)
            throw new ArgumentException("The tensor row exceeds the supported length.", nameof(row));
        var sum = default(Vector3d);
        foreach (var (i, j, coefficient) in row)
        {
            if ((uint)i >= (uint)U.ControlCount || (uint)j >= (uint)V.ControlCount || !double.IsFinite(coefficient))
                throw new ArgumentException("The tensor row contains an invalid term.", nameof(row));
            sum = sum.Add(points[i * V.ControlCount + j].OffsetFrom(default).Scale(coefficient));
        }
        return sum.IsFinite ? sum : throw new ArithmeticException("The evaluated tensor row is nonfinite.");
    }

    /// <summary>Gets the directed unit normal from the right-sided first partials.</summary>
    /// <returns>True if the control net and parameter are valid and the cross product has finite length above 1e-9.</returns>
    public bool TryEvaluateNormal(ReadOnlySpan<Point3d> points, Point2d parameter, out Vector3d normal)
    {
        normal = default;
        Span<TensorBasisTerm> row = stackalloc TensorBasisTerm[RowLength];
        try
        {
            WriteRow(parameter, 1, 0, row);
            var du = Apply(points, row);
            WriteRow(parameter, 0, 1, row);
            var cross = du.Cross(Apply(points, row));
            var length = Math.Sqrt(cross.LengthSquared);
            if (!(length > 1e-9 && double.IsFinite(length)))
                return false;
            normal = cross.Divide(length);
            return true;
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException)
        {
            return false;
        }
    }

    private static int ReadAxis(SplineSpace axis, double parameter, SplineKnotSide side, int order, Span<double> rows)
    {
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        var (start, end) = axis.Domain;
        Span<ScaledNumber> workspace = stackalloc ScaledNumber[(Math.Min(order, axis.Degree) + 1) * (axis.Degree + 1)];
        return SplineKnots.WriteBasisDerivatives(axis.Knots, axis.Degree, axis.ControlCount, Math.Clamp(parameter, start, end),
            side, workspace, rows);
    }
}
