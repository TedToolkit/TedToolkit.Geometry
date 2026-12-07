// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the solid acceptance sequence in topology/brep.rs and instance checks in validation.

namespace TedToolkit.Geometry;

/// <summary>The result of the managed closed-solid checks.</summary>
public enum BrepSolidCheckStatus
{
    /// <summary>The topology and measured gaps passed, and the volume is proved positive.</summary>
    Outward,
    /// <summary>The managed topology has a structural issue.</summary>
    InvalidTopology,
    /// <summary>The requested manifold solid topology is absent.</summary>
    NotManifold,
    /// <summary>The topology does not represent closed solids even when contacts are allowed.</summary>
    NotClosedSolids,
    /// <summary>An edge tolerance reaches or exceeds the body-relative limit.</summary>
    InvalidEdgeTolerance,
    /// <summary>A vertex tolerance failed its size or clearance check.</summary>
    InvalidVertexTolerance,
    /// <summary>A face loop has the wrong UV winding.</summary>
    InvalidLoopOrientation,
    /// <summary>A face loop's UV winding could not be determined.</summary>
    UnresolvedLoopOrientation,
    /// <summary>Two face loops have invalid nesting or share a topological vertex.</summary>
    InvalidFaceLoops,
    /// <summary>A measured geometry gap exceeds its individual tolerance.</summary>
    InvalidToleranceGap,
    /// <summary>A required geometry gap could not be measured.</summary>
    UnmeasuredToleranceGap,
    /// <summary>An inner shell lies outside its recorded parent shell or inside a different shell.</summary>
    InvalidShellContainment,
    /// <summary>The direct container of an inner shell could not be determined.</summary>
    UnresolvedShellContainment,
    /// <summary>The stored geometry could not be used to enclose the body's volume.</summary>
    VolumeUnavailable,
    /// <summary>The body's signed volume is proved negative.</summary>
    NegativeVolume,
    /// <summary>The volume interval still includes zero.</summary>
    UndecidedVolume,
    /// <summary>A face has an invalid parameter rectangle or a geometrically degenerate support.</summary>
    InvalidFaceSurface,
    /// <summary>A face's surface geometry could not be evaluated.</summary>
    UnmeasuredFaceSurface,
    /// <summary>A face vertex has no occurrence or could not be classified onto the face.</summary>
    InvalidFaceVertices,
    /// <summary>A bounded spatial edge is shorter than its stored tolerance.</summary>
    EdgeShorterThanTolerance,
}

/// <summary>The first finding and its available evidence from a closed-solid check.</summary>
/// <param name="Status">The outcome of the check.</param>
/// <param name="TopologyIssues">Reference, ownership or region-connectivity issues, when found.</param>
/// <param name="VertexToleranceIssues">Size or clearance issues, when found.</param>
/// <param name="Edge">The edge whose tolerance exceeded the size limit or its measured length.</param>
/// <param name="Loop">The first loop with wrong or unresolved winding.</param>
/// <param name="FaceLoopIssue">The first invalid relationship between two face loops.</param>
/// <param name="Shell">The first inner shell whose direct containment failed or could not be determined.</param>
/// <param name="Gaps">The gap measurements if that stage ran.</param>
/// <param name="Volume">The certified volume interval if one was obtained.</param>
public sealed record BrepSolidCheck(BrepSolidCheckStatus Status, IReadOnlyList<BrepTopologyIssue>? TopologyIssues = null,
    IReadOnlyList<BrepVertexToleranceIssue>? VertexToleranceIssues = null, BrepEdgeId? Edge = null, BrepLoopId? Loop = null,
    BrepFaceLoopIssue? FaceLoopIssue = null, BrepShellId? Shell = null,
    BrepToleranceGapReport? Gaps = null, BrepVolumeEnclosure? Volume = null)
{
    /// <summary>Gets whether the checked solid faces out and passed each preceding stage.</summary>
    public bool IsOutward => Status == BrepSolidCheckStatus.Outward;

    /// <summary>Gets the face and its surface findings when that stage failed.</summary>
    public (BrepFaceId Face, BrepFaceSurfaceIssues Issues)? FaceSurfaceIssue { get; init; }

    /// <summary>Gets the first pole that requires a vertex when the face pole check failed.</summary>
    public BrepFacePoleCheck? FacePoleIssue { get; init; }

    /// <summary>Gets the first offending face vertex, when found.</summary>
    public (BrepFaceId Face, BrepFaceVertexIssue Issue)? FaceVertexIssue { get; init; }
}

public sealed partial class Brep
{
    /// <summary>Checks closed incidence, tolerances, faces, shell containment, and oriented volume.</summary>
    /// <param name="allowTouchingSolids">Allows closed solids joined along edges or vertices.</param>
    /// <param name="cancellationToken">Cancels the geometry and topology scans.</param>
    /// <returns>The first failed stage or a positive-volume result.</returns>
    /// <remarks>When an exact edge or vertex stores zero extra tolerance, this check uses the body tolerance
    /// for its numerical gap measurements.</remarks>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepSolidCheck CheckOutwardSolid(bool allowTouchingSolids = false, CancellationToken cancellationToken = default)
    {
        var topology = CheckTopology(cancellationToken);
        if (topology.Length != 0)
            return new(BrepSolidCheckStatus.InvalidTopology, TopologyIssues: Array.AsReadOnly(topology));
        if (allowTouchingSolids)
        {
            if (!IsClosedTouchingSolids)
                return new(BrepSolidCheckStatus.NotClosedSolids);
        }
        else if (!IsManifoldSolid)
            return new(BrepSolidCheckStatus.NotManifold);

        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (IsEdgeToleranceTooWide(_edges[i].Tolerance))
                return new(BrepSolidCheckStatus.InvalidEdgeTolerance, Edge: new(i));
        }
        var vertexTolerances = GetVertexToleranceIssues(cancellationToken);
        if (vertexTolerances.Length != 0)
            return new(BrepSolidCheckStatus.InvalidVertexTolerance, VertexToleranceIssues: Array.AsReadOnly(vertexTolerances));

        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (HasShortEdgeForSolidCheck(_edges[i], cancellationToken))
                return new(BrepSolidCheckStatus.EdgeShorterThanTolerance, Edge: new(i));
        }

        for (var i = 0; i < _faces.Length; i++)
        {
            var face = new BrepFaceId(i);
            var support = CheckFaceSurface(face, cancellationToken: cancellationToken);
            if (support != BrepFaceSurfaceIssues.None)
                return new(support == BrepFaceSurfaceIssues.Unmeasured ? BrepSolidCheckStatus.UnmeasuredFaceSurface :
                    BrepSolidCheckStatus.InvalidFaceSurface) { FaceSurfaceIssue = (face, support) };
            try
            {
                foreach (var pole in CheckFacePoles(face, cancellationToken))
                    if (pole.RequiresVertex)
                        return new(BrepSolidCheckStatus.InvalidFaceSurface)
                        {
                            FaceSurfaceIssue = (face, BrepFaceSurfaceIssues.UnmarkedPole),
                            FacePoleIssue = pole,
                        };
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                return new(BrepSolidCheckStatus.UnmeasuredFaceSurface) { FaceSurfaceIssue = (face, BrepFaceSurfaceIssues.Unmeasured) };
            }
            var loops = _faces[i].Loops;
            for (var j = 0; j < loops.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var loop = GetLoop(loops[j]);
                var orientation = ReadSolidLoopOrientation(face, loops[j], loop, cancellationToken);
                var expected = j == 0 ? BrepLoopOrientation.Counterclockwise : BrepLoopOrientation.Clockwise;
                if (orientation == BrepLoopOrientation.Undetermined)
                    return new(BrepSolidCheckStatus.UnresolvedLoopOrientation, Loop: loops[j]);
                if (orientation != expected)
                    return new(BrepSolidCheckStatus.InvalidLoopOrientation, Loop: loops[j]);
            }
            if (CheckFaceLoops(face, cancellationToken: cancellationToken) is [var issue, ..])
                return new(BrepSolidCheckStatus.InvalidFaceLoops, Loop: issue.Loop, FaceLoopIssue: issue);
            if (CheckFaceVertices(face, cancellationToken) is [var vertexIssue, ..])
                return new(BrepSolidCheckStatus.InvalidFaceVertices, Loop: vertexIssue.Loop) { FaceVertexIssue = (face, vertexIssue) };
        }

        BrepToleranceGapReport gaps;
        try
        {
            gaps = RunToleranceGapPass(update: false, BrepToleranceScope.Body, cancellationToken, exactEntityZone: Tolerance).Report;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return new(BrepSolidCheckStatus.UnmeasuredToleranceGap);
        }
        if (!gaps.Issues.IsEmpty)
            return new(BrepSolidCheckStatus.InvalidToleranceGap, Gaps: gaps);
        if (gaps.UnmeasuredGapCount != 0)
            return new(BrepSolidCheckStatus.UnmeasuredToleranceGap, Gaps: gaps);

        ShellContainmentSearch? containment = null;
        foreach (var region in _regions)
        {
            if (region.IsExterior)
                continue;
            var shells = region.Shells;
            for (var i = 1; i < shells.Length; i++)
            {
                containment ??= new(this, cancellationToken);
                var placement = containment.Classify(shells[i], shells[0]);
                if (placement != BrepShellContainment.DirectlyInside)
                    return new(placement == BrepShellContainment.Outside ? BrepSolidCheckStatus.InvalidShellContainment
                        : BrepSolidCheckStatus.UnresolvedShellContainment, Shell: shells[i], Gaps: gaps);
            }
        }
        if (!TryGetVolumeEnclosureCore(out var volume, signOnly: true, cancellationToken))
            return new(BrepSolidCheckStatus.VolumeUnavailable, Gaps: gaps);
        var status = volume.Sign switch
        {
            BrepVolumeSign.Positive => BrepSolidCheckStatus.Outward,
            BrepVolumeSign.Negative => BrepSolidCheckStatus.NegativeVolume,
            _ => BrepSolidCheckStatus.UndecidedVolume,
        };
        return new(status, Gaps: gaps, Volume: volume);
    }

    private static bool HasShortEdgeForSolidCheck(BrepEdge edge, CancellationToken cancellationToken)
    {
        if (edge.Tolerance <= EdgeValidationZero || edge.Curve is not { } curve || edge.Interval.IsInitial ||
            !(curve.DomainStart <= curve.DomainEnd) || edge.Interval.Min < curve.DomainStart - EdgeValidationZero ||
            edge.Interval.Max > curve.DomainEnd + EdgeValidationZero)
            return false;
        var interval = new ParameterInterval(Math.Clamp(edge.Interval.Min, curve.DomainStart, curve.DomainEnd),
            Math.Clamp(edge.Interval.Max, curve.DomainStart, curve.DomainEnd));
        try
        {
            return MeasureEdgeValidationLength(interval, curve.Evaluate, cancellationToken) < edge.Tolerance - EdgeValidationZero;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private BrepLoopOrientation ReadSolidLoopOrientation(BrepFaceId face, BrepLoopId id, BrepLoop loop,
        CancellationToken cancellationToken)
    {
        if (loop.Vertex.HasValue)
            return BrepLoopOrientation.Clockwise;
        for (var i = 0; i < loop.TrimCount; i++)
            if (loop.GetTrim(i).ParameterCurve is null)
                return BrepLoopOrientation.Undetermined;
        try
        {
            return GetFaceLoopOrientation(face, id, cancellationToken);
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return BrepLoopOrientation.Undetermined;
        }
    }
}
