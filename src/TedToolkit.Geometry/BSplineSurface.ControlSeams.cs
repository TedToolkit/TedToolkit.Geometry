// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's nurbs/srf_seam.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Explains why two boundary rows cannot share their control points.</summary>
public enum SurfaceControlSeamMismatchKind
{
    /// <summary>The first boundary has unclamped knots across the seam.</summary>
    FirstSideUnclamped,
    /// <summary>The second boundary has unclamped knots across the seam.</summary>
    SecondSideUnclamped,
    /// <summary>The degrees along the boundaries differ.</summary>
    Degree,
    /// <summary>The expanded knot counts along the boundaries differ.</summary>
    KnotCount,
    /// <summary>A knot differs after normalization and orientation.</summary>
    Knots,
    /// <summary>A weight differs after normalizing by its first boundary weight.</summary>
    Weights,
    /// <summary>The geometry differs by more than the tolerance.</summary>
    Points,
}

/// <summary>Reports the first incompatibility in a control seam.</summary>
/// <param name="Kind">The incompatibility.</param>
/// <param name="Index">The zero-based boundary control or expanded knot index, when applicable.</param>
/// <param name="Gap">The spatial separation for a point mismatch.</param>
/// <param name="FirstValue">The first degree or knot count when those differ.</param>
/// <param name="SecondValue">The second degree or knot count when those differ.</param>
public readonly record struct SurfaceControlSeamMismatch(SurfaceControlSeamMismatchKind Kind, int? Index = null,
    double? Gap = null, int? FirstValue = null, int? SecondValue = null);

/// <summary>Pairs control indices on the first and second boundary.</summary>
public readonly record struct SurfaceControlPointPair(SurfaceControlPointIndex First, SurfaceControlPointIndex Second);

/// <summary>The corresponding control pairs of a spline seam, or the reason it has no correspondence.</summary>
public sealed class SurfaceControlSeam
{
    internal SurfaceControlSeam(ImmutableArray<SurfaceControlPointPair> pairs, SurfaceControlSeamMismatch? mismatch = null)
    {
        Pairs = pairs;
        Mismatch = mismatch;
    }

    /// <summary>Gets the pairs in increasing parameter order on the first boundary.</summary>
    public ImmutableArray<SurfaceControlPointPair> Pairs { get; }

    /// <summary>Gets the incompatibility, if any.</summary>
    public SurfaceControlSeamMismatch? Mismatch { get; }
}

public sealed partial class BSplineSurface
{
    private const double ControlSeamParameterTolerance = 1.2e-8;

    /// <summary>Pairs the controls of two compatible spline boundaries.</summary>
    /// <param name="side">One side of this surface's active parameter rectangle.</param>
    /// <param name="other">The second spline surface.</param>
    /// <param name="otherSide">One side of the second surface's active parameter rectangle.</param>
    /// <param name="tolerance">The finite nonnegative distance allowed between paired controls.</param>
    /// <returns>The pairs or the first reason the boundaries cannot share their controls.</returns>
    /// <remarks>The first two controls determine the orientation. The full expanded knot vector and relative
    /// weights are checked in that orientation. The direction across each selected side must be clamped at that side.</remarks>
    /// <exception cref="ArgumentNullException">The second surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A side or the tolerance is invalid.</exception>
    public SurfaceControlSeam MatchBoundaryControlPoints(SurfaceBoundarySides side, BSplineSurface other,
        SurfaceBoundarySides otherSide, double tolerance = 1e-5)
    {
        ArgumentNullException.ThrowIfNull(other);
        ValidateTieTolerance(tolerance);
        var first = new BoundaryControlRow(this, side);
        var second = new BoundaryControlRow(other, otherSide);
        if (!first.Clamped)
            return Failure(new(SurfaceControlSeamMismatchKind.FirstSideUnclamped));
        if (!second.Clamped)
            return Failure(new(SurfaceControlSeamMismatchKind.SecondSideUnclamped));
        if (first.Degree != second.Degree)
            return Failure(new(SurfaceControlSeamMismatchKind.Degree, FirstValue: first.Degree, SecondValue: second.Degree));
        if (first.Knots.Length != second.Knots.Length)
            return Failure(new(SurfaceControlSeamMismatchKind.KnotCount, FirstValue: first.Knots.Length, SecondValue: second.Knots.Length));

        var last = first.Count - 1;
        var forward = Math.Max(Gap(0, 0), Gap(1, 1));
        var reversed = forward > tolerance;
        if (reversed)
        {
            var backward = Math.Max(Gap(0, last), Gap(1, last - 1));
            if (backward > tolerance)
                return Failure(new(SurfaceControlSeamMismatchKind.Points, Index: 0, Gap: Math.Min(forward, backward)));
        }

        var firstKnots = first.Knots;
        var secondKnots = second.Knots;
        for (var i = 0; i < firstKnots.Length; i++)
        {
            var a = (firstKnots[i] - firstKnots[0]) / (firstKnots[^1] - firstKnots[0]);
            var b = (reversed ? secondKnots[^1] - secondKnots[^(i + 1)] : secondKnots[i] - secondKnots[0]) /
                (secondKnots[^1] - secondKnots[0]);
            if (Math.Abs(a - b) > ControlSeamParameterTolerance)
                return Failure(new(SurfaceControlSeamMismatchKind.Knots, Index: i));
        }

        var anchorA = first.Weight(0);
        var anchorB = second.Weight(Twin(0));
        var pairs = ImmutableArray.CreateBuilder<SurfaceControlPointPair>(first.Count);
        for (var i = 0; i <= last; i++)
        {
            var j = Twin(i);
            if (!(Math.Abs(first.Weight(i) / anchorA - second.Weight(j) / anchorB) <= ControlSeamParameterTolerance))
                return Failure(new(SurfaceControlSeamMismatchKind.Weights, Index: i));
            var gap = Gap(i, j);
            if (gap > tolerance)
                return Failure(new(SurfaceControlSeamMismatchKind.Points, Index: i, Gap: gap));
            pairs.Add(new(first.Index(i), second.Index(j)));
        }
        return new(pairs.MoveToImmutable());

        static SurfaceControlSeam Failure(SurfaceControlSeamMismatch mismatch) => new([], mismatch);
        int Twin(int index) => reversed ? last - index : index;
        double Gap(int i, int j) => first.Point(i).OffsetFrom(second.Point(j)).Length;
    }

    private readonly struct BoundaryControlRow
    {
        private readonly BSplineSurface _surface;
        private readonly bool _fixedU;
        private readonly int _fixedIndex;

        internal BoundaryControlRow(BSplineSurface surface, SurfaceBoundarySides side)
        {
            _surface = surface;
            _fixedU = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;
            var fixedCount = _fixedU ? surface.ControlPointCountU : surface.ControlPointCountV;
            var fixedDegree = _fixedU ? surface.DegreeU : surface.DegreeV;
            var fixedKnots = _fixedU ? surface.KnotsU : surface.KnotsV;
            var atStart = side switch
            {
                SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV => true,
                SurfaceBoundarySides.MaximumU or SurfaceBoundarySides.MaximumV => false,
                _ => throw new ArgumentOutOfRangeException(nameof(side), "Select one boundary side."),
            };
            _fixedIndex = atStart ? 0 : fixedCount - 1;
            Clamped = atStart ? fixedKnots[0] == fixedKnots[fixedDegree] : fixedKnots[^1] == fixedKnots[fixedCount];
        }

        internal bool Clamped { get; }
        internal int Count => _fixedU ? _surface.ControlPointCountV : _surface.ControlPointCountU;
        internal int Degree => _fixedU ? _surface.DegreeV : _surface.DegreeU;
        internal ReadOnlySpan<double> Knots => _fixedU ? _surface.KnotsV : _surface.KnotsU;
        internal SurfaceControlPointIndex Index(int at) => _fixedU ? new(_fixedIndex, at) : new(at, _fixedIndex);
        internal Point3d Point(int at) => _surface._controlPoints[FlatIndex(at)];
        internal double Weight(int at) => _surface._weights.Length == 0 ? 1 : _surface._weights[FlatIndex(at)];
        private int FlatIndex(int at) => _fixedU ? _fixedIndex * _surface._countV + at : at * _surface._countV + _fixedIndex;
    }
}
