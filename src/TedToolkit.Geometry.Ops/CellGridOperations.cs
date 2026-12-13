// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/cell_grid.rs::cell_center and its stored cell geometry.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Evaluates planar lattice geometry from portable settings.</summary>
public static class CellGridOperations
{
    /// <summary>Returns the center of the cell at the specified lattice index.</summary>
    /// <param name="specification">The portable grid settings.</param>
    /// <param name="index">The signed lattice index.</param>
    /// <returns>The center in sketch coordinates.</returns>
    /// <inheritdoc cref="CellGridLattice(CellGridSpecification)" path="/exception"/>
    public static Coordinate2 GetCenter(CellGridSpecificationRecord specification, CellGridIndex index)
    {
        var center = new CellGridLattice(CellGridConverter.ToKernel(specification)).GetCenter(index);
        return new(center.X, center.Y);
    }

    /// <summary>Returns the complete cell at the specified lattice index.</summary>
    /// <param name="specification">The portable grid settings.</param>
    /// <param name="index">The signed lattice index.</param>
    /// <returns>The cell's portable geometry in sketch coordinates.</returns>
    /// <inheritdoc cref="CellGridLattice.GetWholeCell" path="/exception"/>
    /// <inheritdoc cref="CellGridLattice(CellGridSpecification)" path="/exception"/>
    public static WholeGridCellRecord GetWholeCell(CellGridSpecificationRecord specification, CellGridIndex index) =>
        CellGridConverter.ToRecord(new CellGridLattice(CellGridConverter.ToKernel(specification)).GetWholeCell(index));

    /// <summary>Plans indexed openings from portable field loops and lattice settings.</summary>
    /// <param name="field">Closed boundary loops in sketch coordinates, including nested holes.</param>
    /// <param name="specification">The portable grid settings.</param>
    /// <param name="cancellationToken">Requests cancellation during conversion and planning.</param>
    /// <returns>The portable openings and their aggregate measures.</returns>
    /// <inheritdoc cref="CellGridLattice.Plan" path="/exception"/>
    public static CellGridPlanRecord Plan(ReadOnlySpan<PlanarProfileLoopRecord> field, CellGridSpecificationRecord specification,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ValidateField(field);
        var lattice = new CellGridLattice(CellGridConverter.ToKernel(specification));
        return CellGridConverter.ToRecord(lattice.Plan(ReadField(field, cancellationToken), cancellationToken));
    }

    /// <summary>Returns the origin of the sketched cell at the signed lattice index.</summary>
    /// <param name="specification">The portable grid placement settings.</param>
    /// <param name="cell">The portable cell layout. The profile and web do not affect this query.</param>
    /// <param name="index">The signed lattice coordinates.</param>
    /// <returns>The cell origin in sketch coordinates.</returns>
    /// <inheritdoc cref="CellGridSketch.GetCenter" path="/exception"/>
    public static Coordinate2 GetSketchCenter(CellGridSpecificationRecord specification, SketchCellRecord cell, CellGridIndex index)
    {
        var center = CellGridSketch.GetCenter(CellGridConverter.ToKernel(specification), CellGridConverter.ToKernelSketchLayout(cell), index);
        return new(center.X, center.Y);
    }

    /// <summary>Plans openings made from one repeated sketched cell.</summary>
    /// <param name="field">The closed field boundaries, including nested keep-outs.</param>
    /// <param name="cell">The portable sketched cell and its lattice layout.</param>
    /// <param name="specification">The grid placement, web and boundary clipping settings.</param>
    /// <param name="cancellationToken">Requests cancellation during conversion and planning.</param>
    /// <returns>The portable openings and their aggregate measures.</returns>
    /// <inheritdoc cref="CellGridSketch.Plan" path="/remarks"/>
    /// <inheritdoc cref="CellGridSketch.Plan" path="/exception"/>
    public static CellGridPlanRecord PlanSketch(ReadOnlySpan<PlanarProfileLoopRecord> field, SketchCellRecord cell,
        CellGridSpecificationRecord specification, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var settings = CellGridConverter.ToKernel(specification);
        CellGridSketch.ValidatePlanningOptions(settings);
        ArgumentNullException.ThrowIfNull(cell);
        ArgumentNullException.ThrowIfNull(cell.Profile);
        if (!cell.Profile.Segments.IsDefault && cell.Profile.Segments.Length > CellGridSketch.MaximumProfileSegments)
            throw new ArgumentException("A sketched cell supports at most 256 profile segments.", nameof(cell));
        var sketch = CellGridConverter.ToKernel(cell);
        ValidateField(field);
        return CellGridConverter.ToRecord(CellGridSketch.Plan(ReadField(field, cancellationToken), sketch, settings, cancellationToken));
    }

    private static void ValidateField(ReadOnlySpan<PlanarProfileLoopRecord> field)
    {
        if (field.Length > 2000)
            throw new ArgumentException("A cell field supports at most 2000 loops.", nameof(field));
        var count = 0;
        foreach (var loop in field)
        {
            ArgumentNullException.ThrowIfNull(loop);
            var pieces = loop.Segments.IsDefault ? 0 : loop.Segments.Length;
            if (pieces > 100_000 - count)
                throw new ArgumentException("The field exceeds 100,000 boundary segments.", nameof(field));
            count += pieces;
        }
    }

    private static PlanarProfileLoop[] ReadField(ReadOnlySpan<PlanarProfileLoopRecord> field, CancellationToken cancellationToken)
    {
        var outlines = new PlanarProfileLoop[field.Length];
        for (var i = 0; i < field.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            outlines[i] = PlanarProfileConverter.ToKernel(field[i]);
        }
        return outlines;
    }
}
