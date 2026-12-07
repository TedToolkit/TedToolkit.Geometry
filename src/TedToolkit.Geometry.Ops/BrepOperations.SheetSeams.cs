// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sheet_seams in SolidCore's solidcore-ops/src/continuity.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A boundary edge by sheet input index and edge index in that sheet's record.</summary>
public readonly record struct SheetBoundaryEdge(int SheetIndex, BrepEdgeId Edge);

/// <summary>Two boundary edges from separate sheets, with the earlier sheet first.</summary>
public readonly record struct SheetBoundaryPair(SheetBoundaryEdge First, SheetBoundaryEdge Second);

/// <summary>A certified common run between two sheets and its sampled continuity.</summary>
/// <param name="Boundary">The two edges that supply the run.</param>
/// <param name="FirstFractions">The run as fractions of the first edge interval.</param>
/// <param name="SecondFractions">The run as fractions of the second edge interval.</param>
/// <param name="Continuity">The report sampled on the first edge. Whole-edge tangency is unavailable across separate edges.</param>
public sealed record SheetSeamReport(SheetBoundaryPair Boundary, ParameterInterval FirstFractions,
    ParameterInterval SecondFractions, SeamContinuityReport Continuity);

/// <summary>Measured common runs, candidate pairs without an overlap proof, and proved pairs without a usable station.</summary>
public sealed record BrepSheetSeams(ReadOnlyMemory<SheetSeamReport> Seams, ReadOnlyMemory<SheetBoundaryPair> Unproved,
    ReadOnlyMemory<SheetBoundaryPair> Unmeasured);

public static partial class BrepOperations
{
    /// <summary>Finds common boundary runs of separate sheets and measures continuity along their first edge.</summary>
    /// <param name="sheets">At least two distinct sheet records in the desired traversal order.</param>
    /// <param name="joinDistance">The positive finite distance used to certify the common runs.</param>
    /// <param name="stationCount">The number of stations per run, between 3 and 257 inclusive.</param>
    /// <param name="tolerances">The finite nonnegative continuity limits for the five differences.</param>
    /// <param name="cancellationToken">Cancels work during boundary traversal and overlap certification.</param>
    /// <returns>The results in sheet-pair order and then in first and second edge order within each pair.</returns>
    /// <remarks>The facing side of the second sheet follows the orientation that sewing would use across the run.</remarks>
    /// <exception cref="ArgumentException">A sheet instance occurs twice or fewer than two sheets are supplied.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The join distance, station count or tolerances are invalid.</exception>
    /// <exception cref="NotSupportedException">A boundary face has no resolvable outward use.</exception>
    public static BrepSheetSeams GetSheetSeams(ReadOnlySpan<BrepRecord> sheets, double joinDistance, int stationCount,
        SeamContinuityTolerances tolerances, CancellationToken cancellationToken = default)
    {
        if (sheets.Length < 2)
            throw new ArgumentException("At least two distinct sheet records are required.", nameof(sheets));
        if (!(joinDistance > 0 && double.IsFinite(joinDistance)))
            throw new ArgumentOutOfRangeException(nameof(joinDistance));
        Span<double> limits = stackalloc double[5];
        ReadContinuityLimits(stationCount, tolerances, limits);
        cancellationToken.ThrowIfCancellationRequested();

        var seen = new HashSet<BrepRecord>(ReferenceEqualityComparer.Instance);
        foreach (var sheet in sheets)
        {
            ArgumentNullException.ThrowIfNull(sheet, nameof(sheets));
            if (!seen.Add(sheet))
                throw new ArgumentException("A sheet record occurs more than once.", nameof(sheets));
        }

        var boundaries = new List<SheetBoundary>[sheets.Length];
        for (var i = 0; i < sheets.Length; i++)
        {
            var body = BrepConverter.ToKernel(sheets[i]);
            var edges = new List<SheetBoundary>();
            for (var j = 0; j < body.Edges.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = new BrepEdgeId(j);
                if (body.GetOutwardBoundaryFaceUse(edge) is { } use)
                    edges.Add(new(new(i, edge), body.GetEdge(edge), body.GetFace(use.FaceUse.Face),
                        use.FaceUse.IsReversed, use.RunsForward));
            }
            boundaries[i] = edges;
        }

        var seams = new List<SheetSeamReport>();
        var unproved = new List<SheetBoundaryPair>();
        var unmeasured = new List<SheetBoundaryPair>();
        for (var i = 0; i < boundaries.Length; i++)
            for (var j = i + 1; j < boundaries.Length; j++)
                foreach (var first in boundaries[i])
                    foreach (var second in boundaries[j])
                    {
                        var result = CurveProximity.FindOverlap(first.Edge.Curve, first.Edge.Interval,
                            second.Edge.Curve, second.Edge.Interval, joinDistance, cancellationToken);
                        if (result.Run is not { } run)
                            continue;
                        var pair = new SheetBoundaryPair(first.Id, second.Id);
                        if (result.Status == CurveOverlapStatus.Unproved)
                        {
                            unproved.Add(pair);
                            continue;
                        }
                        // The two traversals of a sewn seam follow opposite physical directions.
                        var agrees = (first.RunsForward == second.RunsForward) != run.SameDirection;
                        var stations = SeamContinuityQueries.Sample(first.Edge.Curve, first.Edge.Interval,
                            (first.Face, first.IsReversed), (second.Face, second.IsReversed ^ !agrees), stationCount,
                            run.FirstFractions.Min, run.FirstFractions.Max);
                        if (stations.Length == 0)
                            unmeasured.Add(pair);
                        else
                            seams.Add(new(pair, run.FirstFractions, run.SecondFractions,
                                GradeSeam(first.Id.Edge, stations, limits, tangency: null)));
                    }
        return new(seams.ToArray(), unproved.ToArray(), unmeasured.ToArray());
    }

    private readonly record struct SheetBoundary(SheetBoundaryEdge Id, BrepEdge Edge, BrepFace Face, bool IsReversed, bool RunsForward);
}
