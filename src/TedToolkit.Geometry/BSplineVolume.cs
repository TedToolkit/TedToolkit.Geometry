// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the control lattice and queries in surface/b_spline_volume.rs and b_spline_volume_n_lib.rs.

namespace TedToolkit.Geometry;

/// <summary>Identifies a parameter direction of a trivariate spline.</summary>
public enum VolumeParameterAxis
{
    /// <summary>The first axis of the control lattice.</summary>
    U,
    /// <summary>The second axis of the control lattice.</summary>
    V,
    /// <summary>The third axis of the control lattice.</summary>
    W,
}

/// <summary>Describes a distinct expanded knot and the continuity guaranteed by its multiplicity.</summary>
/// <param name="Parameter">The coordinate of the knot plane.</param>
/// <param name="Multiplicity">The number of occurrences in the knot vector.</param>
/// <param name="GuaranteedOrder">The polynomial degree less the multiplicity, or null for an end knot.
/// Negative values identify a possible positional break.</param>
public readonly record struct VolumeKnotContinuity(double Parameter, int Multiplicity, int? GuaranteedOrder);

/// <summary>Stores an immutable tensor-product B-spline volume control lattice.</summary>
public sealed partial class BSplineVolume
{
    private readonly int[] _degrees;
    private readonly double[][] _knots;
    private readonly Point3d[] _controlPoints;
    private readonly double[] _weights;
    private readonly int _countV;
    private readonly int _countW;

    /// <summary>Creates a volume from an expanded knot vector in each of the three axes.</summary>
    /// <param name="degreeU">The positive U degree.</param>
    /// <param name="degreeV">The positive V degree.</param>
    /// <param name="degreeW">The positive W degree.</param>
    /// <param name="controlPoints">The finite Cartesian controls, with W varying fastest, then V, then U.</param>
    /// <param name="knotsU">The finite, nondecreasing U knots.</param>
    /// <param name="knotsV">The finite, nondecreasing V knots.</param>
    /// <param name="knotsW">The finite, nondecreasing W knots.</param>
    /// <param name="weights">Empty for a polynomial volume, or one positive finite weight per control.</param>
    /// <remarks>The arrays are copied and the authored knots are retained.</remarks>
    /// <exception cref="ArgumentException">A degree, knot vector, control count, coordinate, or weight is invalid.</exception>
    public BSplineVolume(int degreeU, int degreeV, int degreeW, ReadOnlySpan<Point3d> controlPoints,
        ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV, ReadOnlySpan<double> knotsW,
        ReadOnlySpan<double> weights = default)
    {
        var countU = ValidateAxis(knotsU, degreeU, nameof(knotsU));
        _countV = ValidateAxis(knotsV, degreeV, nameof(knotsV));
        _countW = ValidateAxis(knotsW, degreeW, nameof(knotsW));
        var planeSize = (long)_countV * _countW;
        if (planeSize > controlPoints.Length || planeSize * countU != controlPoints.Length)
            throw new ArgumentException("The control point count must match the U/V/W knot grid.", nameof(controlPoints));
        if (!weights.IsEmpty && weights.Length != controlPoints.Length)
            throw new ArgumentException("Provide one weight per control point.", nameof(weights));
        foreach (var point in controlPoints)
            if (!point.IsFinite)
                throw new ArgumentException("Control point coordinates must be finite.", nameof(controlPoints));
        foreach (var weight in weights)
            if (!(double.IsFinite(weight) && weight > 0))
                throw new ArgumentException("Weights must be positive and finite.", nameof(weights));

        _degrees = [degreeU, degreeV, degreeW];
        _knots = [knotsU.ToArray(), knotsV.ToArray(), knotsW.ToArray()];
        _controlPoints = controlPoints.ToArray();
        _weights = weights.ToArray();
        ParameterDomain = new(knotsU[0], knotsV[0], knotsW[0], knotsU[^1], knotsV[^1], knotsW[^1]);
    }

    /// <summary>Gets the natural parameter box from the outer knots of the volume.</summary>
    public Bounds3d ParameterDomain { get; }

    /// <summary>Gets the control points in W-fastest lattice order.</summary>
    public ReadOnlySpan<Point3d> ControlPoints => _controlPoints;

    /// <summary>Gets the rational weights in lattice order, or an empty span for a polynomial volume.</summary>
    public ReadOnlySpan<double> Weights => _weights;

    /// <summary>Gets the polynomial degree of the requested axis.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The axis is invalid.</exception>
    public int GetDegree(VolumeParameterAxis axis) => _degrees[AxisIndex(axis)];

    /// <summary>Gets the expanded knots of the requested axis.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The axis is invalid.</exception>
    public ReadOnlySpan<double> GetKnots(VolumeParameterAxis axis) => _knots[AxisIndex(axis)];

    /// <summary>Gets the multiplicity-derived continuity at each knot plane.</summary>
    /// <param name="axis">The parameter axis to inspect.</param>
    /// <returns>The minimum guaranteed interior order, or null if there are no interior knots, and the per-knot orders.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The axis is invalid.</exception>
    public (int? MinimumInteriorOrder, VolumeKnotContinuity[] Knots) GetKnotContinuities(VolumeParameterAxis axis)
    {
        var knots = GetKnots(axis);
        var degree = GetDegree(axis);
        var entries = new List<VolumeKnotContinuity>();
        int? minimum = null;
        for (var start = 0; start < knots.Length;)
        {
            var next = start + 1;
            while (next < knots.Length && knots[next] == knots[start])
                next++;
            var multiplicity = next - start;
            int? order = start == 0 || next == knots.Length ? null : degree - multiplicity;
            if (order is { } interior)
                minimum = Math.Min(minimum ?? interior, interior);
            entries.Add(new(knots[start], multiplicity, order));
            start = next;
        }
        return (minimum, entries.ToArray());
    }

    /// <summary>Gets whether an interior knot has less than first-order parametric continuity guaranteed.</summary>
    public bool HasKnotDiscontinuities =>
        GetKnotContinuities(VolumeParameterAxis.U).MinimumInteriorOrder is < 1 ||
        GetKnotContinuities(VolumeParameterAxis.V).MinimumInteriorOrder is < 1 ||
        GetKnotContinuities(VolumeParameterAxis.W).MinimumInteriorOrder is < 1;

    /// <summary>Encloses the full control lattice in world and control-derived basis coordinates.</summary>
    /// <param name="parameterBox">A parameter box inside the natural domain. The full lattice contributes even for a sub-box.</param>
    /// <returns>The axis-aligned box and the box aligned to the averaged U and V edges of the first W layer.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter box is invalid or outside the natural domain.</exception>
    /// <exception cref="ArithmeticException">The control-derived bounds exceed the finite range.</exception>
    public (Bounds3d AxisAligned, PseudoBox3d Oriented) GetControlBounds(Bounds3d parameterBox)
    {
        const double zero = 1e-12;
        if (parameterBox.IsInitial || parameterBox.HasNegativeVolume || !parameterBox.Min.IsFinite ||
            !parameterBox.Max.IsFinite || !parameterBox.IsContainedBy(ParameterDomain, zero))
            throw new ArgumentOutOfRangeException(nameof(parameterBox));

        var p000 = _controlPoints[0];
        var p100 = _controlPoints[^(_countV * _countW)];
        var p010 = _controlPoints[(_countV - 1) * _countW];
        var p110 = _controlPoints[^_countW];
        var first = p000.OffsetFrom(p100).Add(p010.OffsetFrom(p110));
        var second = p000.OffsetFrom(p010).Add(p100.OffsetFrom(p110));
        if (!first.IsFinite || !second.IsFinite)
            throw new ArithmeticException("The control lattice axes exceed the finite range.");
        var oriented = PseudoBox3d.Empty;
        if (first.Length > zero && Frame3d.TryCreateAxes(first, second, out var u, out var v, out var w))
            _ = oriented.TryWithBasis(u, v, w, out oriented);

        var world = Bounds3d.Empty;
        foreach (var point in _controlPoints)
        {
            world = world.Include(point);
            oriented = oriented.Include(point);
        }
        if (!oriented.Intervals.Min.IsFinite || !oriented.Intervals.Max.IsFinite)
            throw new ArithmeticException("The projected control lattice exceeds the finite range.");
        return (world, oriented);
    }

    /// <summary>Finds a parameter seed from the expanded knots of the nearest control point.</summary>
    /// <param name="point">The finite position in model space.</param>
    /// <returns>The three averages of degree plus one knots starting at the control indices. Lattice order breaks ties.</returns>
    /// <exception cref="ArgumentException">The position is nonfinite.</exception>
    public Point3d GetInverseParameterGuess(Point3d point)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The position must be finite.", nameof(point));

        var closest = 0;
        var distance = double.PositiveInfinity;
        for (var i = 0; i < _controlPoints.Length; i++)
        {
            var candidate = _controlPoints[i].OffsetFrom(point).Length;
            if (candidate >= distance)
                continue;
            closest = i;
            distance = candidate;
        }
        return new Point3d(Average(0, closest / (_countV * _countW)),
            Average(1, closest / _countW % _countV), Average(2, closest % _countW));

        double Average(int axis, int start)
        {
            var count = _degrees[axis] + 1;
            var knot = _knots[axis][start];
            var offset = 0d;
            for (var i = 1; i < count; i++)
                offset += (_knots[axis][start + i] - knot) / count;
            return knot + offset;
        }
    }

    private static int AxisIndex(VolumeParameterAxis axis) =>
        (uint)axis <= (uint)VolumeParameterAxis.W ? (int)axis : throw new ArgumentOutOfRangeException(nameof(axis));

    private static int ValidateAxis(ReadOnlySpan<double> knots, int degree, string name)
    {
        if (degree < 1 || knots.Length < 2L * degree + 2)
            throw new ArgumentException("The knot vector is too short for the positive degree.", name);
        var count = knots.Length - degree - 1;
        SplineBasis.ValidateKnots(knots, degree, count, name, requireClamped: false, allowBreaks: true);
        return count;
    }
}
