// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the search diagnostics exposed by ssi/src/{lib,intersect}.rs.

namespace TedToolkit.Geometry;

/// <summary>The condition that stopped a spline patch set search.</summary>
public enum SplinePatchSearchFailureKind
{
    /// <summary>A cell could not be classified by the available geometric proofs.</summary>
    UnresolvedCell,
    /// <summary>The search used its allowed number of regular cell pair visits.</summary>
    CellPairBudgetExceeded,
    /// <summary>A regular slice could not recover a consistent boundary witness.</summary>
    BoundarySolveFailed,
    /// <summary>A traced branch could not be continued consistently inside its cell.</summary>
    TraceContinuationFailed,
    /// <summary>The fitted spatial curve and its UV curves could not meet the requested tolerance.</summary>
    FitFailed,
    /// <summary>The search could not represent a required geometric quantity in finite precision.</summary>
    NumericalFailure,
}

/// <summary>A failure and its location when known.</summary>
/// <param name="Kind">The condition that stopped the search.</param>
/// <param name="FirstPatch">The first side's zero-based chart index, or null for a collection-wide failure.</param>
/// <param name="SecondPatch">The second side's zero-based chart index, or null for a collection-wide failure.</param>
/// <param name="Location">A model-space witness or cell center, if available.</param>
public readonly record struct SplinePatchSearchFailure(SplinePatchSearchFailureKind Kind,
    int? FirstPatch, int? SecondPatch, Point3d? Location);

/// <summary>Work performed by the managed patch set search, including work before a refusal.</summary>
/// <param name="FirstBezierCells">The total number of Bézier cells on the first side.</param>
/// <param name="SecondBezierCells">The total number of Bézier cells on the second side.</param>
/// <param name="CandidatePatchPairs">The patch pairs dispatched after testing their chart bounds.</param>
/// <param name="CandidateCellPairs">The original overlapping cell pairs reached by the regular search.</param>
/// <param name="VisitedCellPairs">The regular cell pairs examined, including subdivisions.</param>
/// <param name="TracedRegularCells">The pairs resolved by a regular slice.</param>
/// <param name="ArcsBeforeAssembly">The open arcs or cell branches submitted for assembly within a pair. Complete analytic loops can bypass this step.</param>
/// <param name="FittedPiecesBeforeAssembly">The fitted pieces submitted for collection-wide assembly.</param>
public readonly record struct SplinePatchSearchStatistics(long FirstBezierCells, long SecondBezierCells, long CandidatePatchPairs,
    long CandidateCellPairs, long VisitedCellPairs, long TracedRegularCells, long ArcsBeforeAssembly, long FittedPiecesBeforeAssembly);

/// <summary>The outcome and diagnostics of a bounded spline patch set search.</summary>
public sealed class SplinePatchSetSearchResult
{
    internal SplinePatchSetSearchResult(SplinePatchSetIntersection? intersection, SplinePatchSearchFailure? failure,
        SplinePatchSearchStatistics statistics) =>
        (Intersection, Failure, Statistics) = (intersection, failure, statistics);

    /// <summary>The complete resolved geometry, including an empty result when the sets are disjoint.</summary>
    public SplinePatchSetIntersection? Intersection { get; }

    /// <summary>The reason the search was unresolved, or null when it succeeded.</summary>
    public SplinePatchSearchFailure? Failure { get; }

    /// <summary>The work performed up to the reported result.</summary>
    public SplinePatchSearchStatistics Statistics { get; }
}

public static partial class SurfaceIntersections
{
    /// <summary>Searches two spline patch sets and reports work counts and any unresolved condition.</summary>
    /// <param name="first">The first side's oriented patches.</param>
    /// <param name="second">The second side's oriented patches.</param>
    /// <param name="tolerance">The positive finite model distance for feature resolution and fit deviation.</param>
    /// <param name="maximumCellPairs">The nonnegative global limit on regular cell pair visits. Zero permits the prior closed and implicit paths.</param>
    /// <param name="minimumCellSize">The positive finite model-space extent at which regular subdivision stops, or null to use the automatic threshold.</param>
    /// <param name="cancellationToken">Cancels pair traversal and cross-patch assembly.</param>
    /// <returns>A complete intersection or a classified failure, with search counts in either case.</returns>
    /// <exception cref="ArgumentNullException">A collection or one of its patches is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, pair limit, or cell size is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SplinePatchSetSearchResult SearchSplinePatchSets(IReadOnlyList<PreparedSplineIntersectionPatch> first,
        IReadOnlyList<PreparedSplineIntersectionPatch> second, double tolerance,
        long maximumCellPairs = 2_000_000, double? minimumCellSize = null, CancellationToken cancellationToken = default)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maximumCellPairs);
        if (minimumCellSize is { } size && !(size > 0 && double.IsFinite(size)))
            throw new ArgumentOutOfRangeException(nameof(minimumCellSize));
        var state = new SplinePatchSearchState(maximumCellPairs, minimumCellSize);
        try
        {
            if (TryIntersectSplinePatchSetsCore(first, second, tolerance, state, out var result, cancellationToken))
                return new(result, null, state.Statistics);
        }
        catch (ArithmeticException)
        {
            return new(null, new SplinePatchSearchFailure(SplinePatchSearchFailureKind.NumericalFailure, null, null, null), state.Statistics);
        }
        return new(null, state.Failure ?? new(SplinePatchSearchFailureKind.NumericalFailure, null, null, null), state.Statistics);
    }

    private sealed class SplinePatchSearchState(long maximumCellPairs, double? minimumCellSize)
    {
        private int? _firstPatch;
        private int? _secondPatch;

        internal SplinePatchSearchFailure? Failure { get; private set; }
        internal double? MinimumCellSize { get; } = minimumCellSize;
        internal long FirstBezierCells;
        internal long SecondBezierCells;
        internal long CandidatePatchPairs;
        internal long CandidateCellPairs;
        internal long VisitedCellPairs;
        internal long TracedRegularCells;
        internal long ArcsBeforeAssembly;
        internal long FittedPiecesBeforeAssembly;

        internal SplinePatchSearchStatistics Statistics => new(FirstBezierCells, SecondBezierCells, CandidatePatchPairs,
            CandidateCellPairs, VisitedCellPairs, TracedRegularCells, ArcsBeforeAssembly, FittedPiecesBeforeAssembly);

        internal void StartPair(int first, int second)
        {
            (_firstPatch, _secondPatch) = (first, second);
            Failure = null;
            CandidatePatchPairs++;
        }

        internal void Fail(SplinePatchSearchFailureKind kind, Point3d? location = null) =>
            Failure = new(kind, _firstPatch, _secondPatch, location is { IsFinite: true } ? location : null);

        internal bool TryVisitCell()
        {
            if (VisitedCellPairs == maximumCellPairs)
                return false;
            VisitedCellPairs++;
            return true;
        }
    }

    private sealed class SplineTraceContinuationException : ArithmeticException
    {
        internal SplineTraceContinuationException(Point3d location)
            : base("A spline section could not be continued across a bounded cell.") => Location = location;

        internal Point3d Location { get; }
    }
}
