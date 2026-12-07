// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmODEIntegrator::PolynomialExtrapolation, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Represents a sequence of vector estimates extrapolated to abscissa zero.</summary>
/// <remarks>Use a separate instance for each concurrently updated sequence.</remarks>
public sealed class PolynomialExtrapolator
{
    internal const int MaximumOrder = 8;
    private readonly double[] _abscissas = new double[MaximumOrder];
    private readonly double[] _estimate;
    private readonly double[] _carry;
    private double[] _table;
    private double[] _workingTable;

    /// <summary>Creates a sequence for extrapolating a fixed number of components.</summary>
    /// <param name="componentCount">The number of components, greater than zero.</param>
    /// <exception cref="ArgumentOutOfRangeException">The component count is nonpositive.</exception>
    public PolynomialExtrapolator(int componentCount)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(componentCount);
        ComponentCount = componentCount;
        var count = checked(componentCount * MaximumOrder);
        _estimate = new double[componentCount];
        _carry = new double[componentCount];
        _table = new double[count];
        _workingTable = new double[count];
    }

    /// <summary>Gets the number of components per estimate.</summary>
    public int ComponentCount { get; }

    /// <summary>Gets the number of accepted estimates in the current sequence.</summary>
    public int Count { get; private set; }

    /// <summary>Discards the current sequence and reuses its workspace for a new one.</summary>
    public void Reset() => Count = 0;

    /// <summary>Appends an estimate and evaluates the resulting interpolating polynomial at zero.</summary>
    /// <param name="abscissa">The finite abscissa of the estimate, distinct from previous entries.</param>
    /// <param name="approximation">One estimated value per component.</param>
    /// <param name="destination">The destination for the extrapolated components.</param>
    /// <param name="correction">The destination for the last correction, or the first approximation for a one-entry sequence.</param>
    /// <returns>Whether the estimate was appended. A sequence can hold up to eight estimates.</returns>
    /// <remarks>
    /// The two written regions must be disjoint. Either may overlap the input. An unsuccessful
    /// append preserves the existing sequence and the destination spans.
    /// </remarks>
    public bool TryAppend(double abscissa, ReadOnlySpan<double> approximation, Span<double> destination, Span<double> correction)
    {
        var size = ComponentCount;
        if (Count == MaximumOrder || approximation.Length != size || destination.Length < size || correction.Length < size
            || destination[..size].Overlaps(correction[..size]) || !double.IsFinite(abscissa) || !OdeIntegrator.AllFinite(approximation))
            return false;

        var delta = _workingTable.AsSpan(Count * size, size);
        approximation.CopyTo(delta);
        approximation.CopyTo(_estimate);
        approximation.CopyTo(_carry);
        for (var order = 0; order < Count; order++)
        {
            var previous = _abscissas[Count - order - 1];
            var distance = previous - abscissa;
            if (distance == 0.0 || !double.IsFinite(distance))
                return false;
            var inverse = 1.0 / distance;
            var nearFactor = abscissa * inverse;
            var farFactor = previous * inverse;
            var offset = order * size;
            for (var i = 0; i < size; i++)
            {
                var change = _carry[i] - _table[offset + i];
                _workingTable[offset + i] = delta[i];
                delta[i] = nearFactor * change;
                _carry[i] = farFactor * change;
                _estimate[i] += delta[i];
            }
            if (!OdeIntegrator.AllFinite(delta) || !OdeIntegrator.AllFinite(_carry))
                return false;
        }
        if (!OdeIntegrator.AllFinite(_estimate))
            return false;

        _abscissas[Count++] = abscissa;
        (_table, _workingTable) = (_workingTable, _table);
        _estimate.AsSpan().CopyTo(destination);
        delta.CopyTo(correction);
        return true;
    }
}
