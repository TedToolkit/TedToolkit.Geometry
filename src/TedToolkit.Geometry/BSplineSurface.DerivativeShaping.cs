// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_SrfShapeDerivConstraints and N_SrfBasisDerivs in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A surface position or partial derivative to displace during shaping.</summary>
/// <param name="Parameters">A point in the active UV rectangle.</param>
/// <param name="OrderU">The nonnegative U derivative order. Zero leaves U undifferentiated.</param>
/// <param name="OrderV">The nonnegative V derivative order. Zero leaves V undifferentiated.</param>
/// <param name="SideU">The side at an interior U knot. The default uses the higher-parameter span.</param>
/// <param name="SideV">The side at an interior V knot. The default uses the higher-parameter span.</param>
public readonly record struct SurfaceDerivativeConstraint(Point2d Parameters, int OrderU = 0, int OrderV = 0,
    SplineKnotSide SideU = SplineKnotSide.Right, SplineKnotSide SideV = SplineKnotSide.Right);

public sealed partial class BSplineSurface
{
    /// <summary>Prepares a reusable displacement solve for the selected surface positions and partial derivatives.</summary>
    /// <param name="constraints">At least one position or partial derivative, in displacement input order.</param>
    /// <param name="movableU">One flag per U control row, or empty to enable every row.</param>
    /// <param name="movableV">One flag per V control column, or empty to enable every column.</param>
    /// <returns>An immutable solve for surfaces with these degrees, knots, and weights.</returns>
    /// <remarks>
    /// Only controls enabled in both axes and supported by a constraint can move. At an active-domain
    /// endpoint the basis uses the in-domain side. Repeated positions or derivative orders are allowed.
    /// </remarks>
    /// <exception cref="ArgumentException">The constraints are empty or a movement mask has the wrong length.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A constraint has an invalid parameter, side, or derivative order.</exception>
    /// <exception cref="ArithmeticException">A coefficient or solve cannot be represented in the supported workspace.</exception>
    public SurfaceDerivativeShaping PrepareDerivativeShaping(ReadOnlySpan<SurfaceDerivativeConstraint> constraints,
        ReadOnlySpan<bool> movableU = default, ReadOnlySpan<bool> movableV = default)
    {
        if (constraints.IsEmpty)
            throw new ArgumentException("Provide at least one surface derivative constraint.", nameof(constraints));
        if (!movableU.IsEmpty && movableU.Length != ControlPointCountU)
            throw new ArgumentException("Provide one movement flag per U control row.", nameof(movableU));
        if (!movableV.IsEmpty && movableV.Length != _countV)
            throw new ArgumentException("Provide one movement flag per V control column.", nameof(movableV));

        var supports = new (int U, int V)[constraints.Length];
        var controls = new List<int>();
        var columns = new Dictionary<int, int>();
        for (var row = 0; row < constraints.Length; row++)
        {
            var constraint = constraints[row];
            ArgumentOutOfRangeException.ThrowIfNegative(constraint.OrderU);
            ArgumentOutOfRangeException.ThrowIfNegative(constraint.OrderV);
            var uv = constraint.Parameters;
            ValidateDerivativeLocation(uv.X, uv.Y, constraint.SideU, constraint.SideV);
            var spanU = SplineBasis.FindSpan(_knotsU, DegreeU, uv.X, constraint.SideU);
            var spanV = SplineBasis.FindSpan(_knotsV, DegreeV, uv.Y, constraint.SideV);
            supports[row] = (spanU, spanV);
            for (var u = spanU - DegreeU; u <= spanU; u++)
                for (var v = spanV - DegreeV; v <= spanV; v++)
                {
                    var control = u * _countV + v;
                    if ((movableU.IsEmpty || movableU[u]) && (movableV.IsEmpty || movableV[v]) &&
                        columns.TryAdd(control, controls.Count))
                        controls.Add(control);
                }
        }

        if (controls.Count == 0)
            return new(this, constraints.Length, [], null);
        if ((long)constraints.Length * controls.Count > Array.MaxLength)
            throw new ArithmeticException("The surface shaping matrix exceeds the supported size.");
        var design = new DenseMatrix(constraints.Length, controls.Count);
        for (var row = 0; row < constraints.Length; row++)
        {
            var constraint = constraints[row];
            var destination = design.GetRowSpan(row);
            if (constraint.OrderU == 0 && constraint.OrderV == 0)
                FillPositionShapingRow(constraint, columns, destination);
            else
                FillDerivativeShapingRow(constraint, supports[row], columns, destination);
        }
        return new(this, constraints.Length, controls.ToArray(), design);
    }

    private void FillPositionShapingRow(SurfaceDerivativeConstraint constraint, Dictionary<int, int> columns,
        Span<double> destination)
    {
        Span<double> basisU = DegreeU < 64 ? stackalloc double[DegreeU + 1] : new double[DegreeU + 1];
        Span<double> basisV = DegreeV < 64 ? stackalloc double[DegreeV + 1] : new double[DegreeV + 1];
        var uv = constraint.Parameters;
        var u = SplineBasis.Evaluate(_knotsU, uv.X, basisU, default, constraint.SideU);
        var v = SplineBasis.Evaluate(_knotsV, uv.Y, basisV, default, constraint.SideV);
        var first = u * _countV + v;
        var rational = _weights.Length != 0;
        var total = default(ScaledNumber);
        if (rational)
            for (var i = 0; i < basisU.Length; i++)
                for (var j = 0; j < basisV.Length; j++)
                    total = total.Add(WeightedBasisValue(first + i * _countV + j, basisU[i], basisV[j]));
        for (var i = 0; i < basisU.Length; i++)
            for (var j = 0; j < basisV.Length; j++)
            {
                var control = first + i * _countV + j;
                if (columns.TryGetValue(control, out var column))
                    destination[column] = rational ? WeightedBasisValue(control, basisU[i], basisV[j]).Divide(total).ToDouble()
                        : basisU[i] * basisV[j];
            }
    }

    private ScaledNumber WeightedBasisValue(int control, double u, double v) =>
        ScaledNumber.From(_weights[control]).Multiply(ScaledNumber.From(u)).Multiply(ScaledNumber.From(v));

    private void FillDerivativeShapingRow(SurfaceDerivativeConstraint constraint, (int U, int V) spans,
        Dictionary<int, int> columns, Span<double> destination)
    {
        var degreeU = DegreeU;
        var degreeV = DegreeV;
        var strideU = degreeU + 1;
        var strideV = degreeV + 1;
        var orderU = constraint.OrderU;
        var orderV = constraint.OrderV;
        var rational = _weights.Length != 0;
        if (!rational && (orderU > degreeU || orderV > degreeV))
            return;

        var lastU = Math.Min(orderU, degreeU);
        var lastV = Math.Min(orderV, degreeV);
        var lengthU = ShapingWorkspace(lastU + 1L, strideU);
        var lengthV = ShapingWorkspace(lastV + 1L, strideV);
        var inverseLength = rational ? ShapingWorkspace(orderU + 1L, orderV + 1L) : 0;
        Span<ScaledNumber> basisU = lengthU <= 64 ? stackalloc ScaledNumber[lengthU] : new ScaledNumber[lengthU];
        Span<ScaledNumber> basisV = lengthV <= 64 ? stackalloc ScaledNumber[lengthV] : new ScaledNumber[lengthV];
        SplineBasis.EvaluateTaylor(_knotsU, degreeU, spans.U, constraint.Parameters.X, lastU, basisU);
        SplineBasis.EvaluateTaylor(_knotsV, degreeV, spans.V, constraint.Parameters.Y, lastV, basisV);

        var first = (spans.U - degreeU) * _countV + spans.V - degreeV;
        var factorial = ScaledNumber.From(1);
        for (var order = 2; order <= orderU; order++)
            factorial = factorial.Multiply(ScaledNumber.From(order));
        for (var order = 2; order <= orderV; order++)
            factorial = factorial.Multiply(ScaledNumber.From(order));

        Span<ScaledNumber> inverse = inverseLength <= 64 ? stackalloc ScaledNumber[inverseLength] : new ScaledNumber[inverseLength];
        if (rational)
            FillInverseShapeWeights(first, (lastU, lastV), (orderU, orderV), basisU, basisV, inverse);
        for (var i = 0; i < strideU; i++)
            for (var j = 0; j < strideV; j++)
            {
                var control = first + i * _countV + j;
                if (!columns.TryGetValue(control, out var column))
                    continue;
                ScaledNumber value;
                if (rational)
                {
                    value = default;
                    for (var u = 0; u <= lastU; u++)
                        for (var v = 0; v <= lastV; v++)
                            value = value.Add(basisU[u * strideU + i].Multiply(basisV[v * strideV + j])
                                .Multiply(inverse[(orderU - u) * (orderV + 1) + orderV - v]));
                    value = value.Multiply(ScaledNumber.From(_weights[control]));
                }
                else
                {
                    value = basisU[orderU * strideU + i].Multiply(basisV[orderV * strideV + j]);
                }
                var coefficient = value.Multiply(factorial).ToDouble();
                if (!double.IsFinite(coefficient))
                    throw new ArithmeticException("A surface shaping coefficient exceeds the finite double range.");
                destination[column] = coefficient;
            }
    }

    private void FillInverseShapeWeights(int first, (int U, int V) last, (int U, int V) order,
        ReadOnlySpan<ScaledNumber> basisU, ReadOnlySpan<ScaledNumber> basisV, Span<ScaledNumber> inverse)
    {
        var stride = last.V + 1;
        var countU = DegreeU + 1;
        var countV = DegreeV + 1;
        var denominatorLength = (last.U + 1) * stride;
        Span<ScaledNumber> weights = denominatorLength <= 64
            ? stackalloc ScaledNumber[denominatorLength] : new ScaledNumber[denominatorLength];
        for (var u = 0; u <= last.U; u++)
            for (var v = 0; v <= last.V; v++)
            {
                var sum = default(ScaledNumber);
                for (var i = 0; i < countU; i++)
                    for (var j = 0; j < countV; j++)
                        sum = sum.Add(basisU[u * countU + i].Multiply(basisV[v * countV + j])
                            .Multiply(ScaledNumber.From(_weights[first + i * _countV + j])));
                weights[u * stride + v] = sum;
            }

        // Taylor multiplication of the weight and its reciprocal has only a nonzero constant term.
        var outputStride = order.V + 1;
        var constant = ScaledNumber.From(1).Divide(weights[0]);
        for (var u = 0; u <= order.U; u++)
            for (var v = 0; v <= order.V; v++)
            {
                var index = u * outputStride + v;
                var sum = default(ScaledNumber);
                for (var i = 0; i <= Math.Min(u, last.U); i++)
                    for (var j = i == 0 ? 1 : 0; j <= Math.Min(v, last.V); j++)
                        sum = sum.Subtract(weights[i * stride + j].Multiply(inverse[index - i * outputStride - j]));
                inverse[index] = index == 0 ? constant : sum.Multiply(constant);
            }
    }

    private static int ShapingWorkspace(long rows, long columns) => rows * columns <= Array.MaxLength
        ? (int)(rows * columns)
        : throw new ArithmeticException("The requested basis derivative workspace exceeds the supported size.");
}
