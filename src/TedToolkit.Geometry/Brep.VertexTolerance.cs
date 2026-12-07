// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/validation/pointers.rs::vertices_to_clear and check_vertex_exclusion.

namespace TedToolkit.Geometry;

/// <summary>The reason a vertex tolerance fails the size and clearance check.</summary>
public enum BrepVertexToleranceIssueKind
{
    /// <summary>The tolerance exceeds the maximum allowed relative to the body's tolerance.</summary>
    ExceedsLimit,
    /// <summary>The tolerance ball is certified to reach unrelated geometry.</summary>
    ReachesUnrelatedGeometry,
    /// <summary>Clearance from unrelated geometry could not be established.</summary>
    ClearanceInconclusive,
}

/// <summary>A failed size or clearance check for a vertex tolerance.</summary>
/// <param name="Vertex">The vertex in the checked body.</param>
/// <param name="Kind">The reason for the finding.</param>
/// <param name="Tolerance">The stored vertex tolerance in model units.</param>
/// <param name="MaximumTolerance">The largest tolerance this check can accept, subject to clearance.</param>
/// <param name="Clearance">The clearance decision and obstacle when a query was needed.</param>
public readonly record struct BrepVertexToleranceIssue(BrepVertexId Vertex, BrepVertexToleranceIssueKind Kind,
    double Tolerance, double MaximumTolerance, BrepClearanceResult? Clearance);

public sealed partial class Brep
{
    private const double WideVertexToleranceRatio = 1000;
    private const double MaximumVertexToleranceFactor = 2;

    private bool IsEdgeToleranceTooWide(double tolerance) =>
        tolerance > 0 && tolerance >= WideVertexToleranceRatio * Tolerance;

    /// <summary>Checks the size and clearance of all stored vertex tolerances.</summary>
    /// <param name="cancellationToken">Cancels the scan and enclosure searches.</param>
    /// <returns>At most one finding per vertex, in vertex-ID order.</returns>
    /// <remarks>At one thousand times the body tolerance, the check requires a clearance proof.
    /// Above twice that limit, the check rejects the tolerance regardless of clearance.
    /// The query assumes the body's topology is intact.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepVertexToleranceIssue[] GetVertexToleranceIssues(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var clearanceThreshold = WideVertexToleranceRatio * Tolerance;
        var maximum = MaximumVertexToleranceFactor * clearanceThreshold;
        var issues = new List<BrepVertexToleranceIssue>();
        for (var i = 0; i < _vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var tolerance = _vertices[i].Tolerance;
            if (tolerance < clearanceThreshold)
                continue;
            var id = new BrepVertexId(i);
            if (tolerance > maximum)
            {
                issues.Add(new(id, BrepVertexToleranceIssueKind.ExceedsLimit, tolerance, maximum, null));
                continue;
            }
            var clearance = GetVertexClearance(id, cancellationToken);
            if (clearance.Status != BrepClearanceStatus.Clear)
            {
                var kind = clearance.Status == BrepClearanceStatus.Contact
                    ? BrepVertexToleranceIssueKind.ReachesUnrelatedGeometry
                    : BrepVertexToleranceIssueKind.ClearanceInconclusive;
                issues.Add(new(id, kind, tolerance, maximum, clearance));
            }
        }
        return issues.ToArray();
    }
}
