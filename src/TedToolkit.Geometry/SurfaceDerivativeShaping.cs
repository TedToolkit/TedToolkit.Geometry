// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the preparation and incremental solve in N_SrfShapeDerivConstraints, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>An immutable system for repeated displacement solves on a fixed spline basis.</summary>
public sealed class SurfaceDerivativeShaping
{
    private readonly BSplineSurface _basis;
    private readonly int[] _controls;
    private readonly DenseMatrix? _transpose;
    private readonly SingularValueDecomposition? _factor;
    private readonly bool _underdetermined;
    private readonly double _singularValueTolerance;

    internal SurfaceDerivativeShaping(BSplineSurface basis, int count, int[] controls, DenseMatrix? design)
    {
        _basis = basis;
        _controls = controls;
        ConstraintCount = count;
        if (design is null)
            return;

        // SMLib applies its singular-value cutoff to the square system used in each case.
        _underdetermined = design.RowCount < design.ColumnCount;
        var overdetermined = design.RowCount > design.ColumnCount;
        _transpose = _underdetermined || overdetermined ? design.Transpose() : null;
        var system = _underdetermined ? design.Multiply(_transpose!) :
            overdetermined ? _transpose!.Multiply(design) : design;
        if (!system.TryFactorSvd(out _factor))
            throw new ArithmeticException("The surface shaping matrix could not be factored.");

        const double tolerance = 6e-8;
        var largest = 0d;
        foreach (var value in _factor.SingularValues)
            largest = Math.Max(largest, value);
        if (largest <= tolerance)
            throw new ArithmeticException("The surface shaping system has no usable singular values.");
        // The native inverse scales the truncation threshold using the last row index.
        _singularValueTolerance = tolerance * (system.RowCount - 1) / system.RowCount;
    }

    /// <summary>Gets the number of requested displacements in one solve.</summary>
    public int ConstraintCount { get; }

    /// <summary>Gets the number of movable controls in the combined support of the constraints.</summary>
    public int MovableControlPointCount => _controls.Length;

    /// <summary>Applies one incremental edit to a surface on the prepared basis.</summary>
    /// <param name="surface">The surface to edit, with the prepared degrees, expanded knots, and weights.</param>
    /// <param name="displacements">One finite Cartesian displacement per constraint, in the preparation order.</param>
    /// <returns>The edited surface, or the input surface when there are no movable controls.</returns>
    /// <remarks>
    /// A displacement of order zero moves a sampled position. Higher orders change the corresponding
    /// partial derivative in the original parameter units. An exact independent solve uses minimum
    /// control motion when underdetermined. Inconsistent constraints are approximated using the
    /// truncated least-squares system. The supplied surface remains unchanged.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentException">The basis, displacement count, or a displacement is invalid.</exception>
    /// <exception cref="ArithmeticException">A shaped control point cannot be represented in finite double precision.</exception>
    public BSplineSurface Apply(BSplineSurface surface, ReadOnlySpan<Vector3d> displacements)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (surface.DegreeU != _basis.DegreeU || surface.DegreeV != _basis.DegreeV ||
            !surface.KnotsU.SequenceEqual(_basis.KnotsU) || !surface.KnotsV.SequenceEqual(_basis.KnotsV) ||
            !surface.Weights.SequenceEqual(_basis.Weights))
            throw new ArgumentException("The surface must have the prepared degrees, knots, and weights.", nameof(surface));
        if (displacements.Length != ConstraintCount)
            throw new ArgumentException("Provide exactly one displacement per constraint.", nameof(displacements));
        foreach (var displacement in displacements)
            if (!displacement.IsFinite)
                throw new ArgumentException("Every displacement must be finite.", nameof(displacements));
        if (_factor is null)
            return surface;

        var values = new double[ConstraintCount];
        for (var i = 0; i < values.Length; i++)
            values[i] = displacements[i].X;
        var x = Solve(values, _factor);
        for (var i = 0; i < values.Length; i++)
            values[i] = displacements[i].Y;
        var y = Solve(values, _factor);
        for (var i = 0; i < values.Length; i++)
            values[i] = displacements[i].Z;
        var z = Solve(values, _factor);

        var points = surface.ControlPoints.ToArray();
        for (var i = 0; i < _controls.Length; i++)
        {
            var control = _controls[i];
            points[control] = points[control].Along(new(x[i], y[i], z[i]), 1);
            if (!points[control].IsFinite)
                throw new ArithmeticException("A shaped control point exceeds the finite double range.");
        }
        return BSplineSurface.CreateUnclamped(surface.DegreeU, surface.DegreeV, points, surface.KnotsU, surface.KnotsV, surface.Weights);
    }

    private double[] Solve(double[] values, SingularValueDecomposition factor)
    {
        var right = _transpose is not null && !_underdetermined ? _transpose.Multiply(values) : values;
        var result = new double[factor.ColumnCount];
        if (!factor.TrySolve(right, result, _singularValueTolerance))
            throw new ArithmeticException("The surface shaping system could not be solved.");
        return _underdetermined ? _transpose!.Multiply(result) : result;
    }
}
