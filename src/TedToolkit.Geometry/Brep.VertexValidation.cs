// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/validation/assert_valid/{vertex,seams}.rs.

namespace TedToolkit.Geometry;

/// <summary>Identifies findings on a vertex and its uses.</summary>
[Flags]
public enum BrepVertexIssues
{
    /// <summary>The requested checks found no issue.</summary>
    None = 0,
    /// <summary>The maximum support gap exceeds the allowed vertex gap.</summary>
    FaceSupportGap = 1,
    /// <summary>At least one face occurrence could not be projected onto its support.</summary>
    UnmeasuredFaceGap = 2,
    /// <summary>A corner has inconsistent endpoint IDs or a point-shell vertex is shared with other topology.</summary>
    InvalidOwnership = 4,
    /// <summary>A vertex sector crosses an unmarked periodic seam.</summary>
    MissingSectorSeam = 8,
    /// <summary>A sector on a periodic support could not be evaluated.</summary>
    UnmeasuredSector = 16,
}

/// <summary>Reports vertex validity and its available geometric witnesses.</summary>
/// <param name="Issues">The combined findings.</param>
/// <param name="FaceGapTolerance">The allowed support gap in model units.</param>
/// <param name="MaximumFaceGap">The largest projected support gap, or null when no projection is available.</param>
/// <param name="MissingSeams">The first offending face and loop and the directions of its missing seams.</param>
public readonly record struct BrepVertexCheck(BrepVertexIssues Issues, double FaceGapTolerance,
    (BrepFaceId Face, BrepFaceVertexUv Projection)? MaximumFaceGap = null,
    (BrepFaceUse Side, BrepLoopId Loop, int Index, SurfaceSeamDirections Directions)? MissingSeams = null);

public sealed partial class Brep
{
    /// <summary>Checks a vertex's incidence, support gaps and periodic sectors.</summary>
    /// <param name="vertex">The vertex in this snapshot.</param>
    /// <param name="cancellationToken">Cancels the incidence and support scans.</param>
    /// <returns>The findings and available witnesses.</returns>
    /// <remarks>The face-gap floor is twice the body tolerance. A vertex tolerance greater than two thousand
    /// times the body tolerance cannot raise the limit. Wire and isolated point-shell vertices have no face gap.
    /// The check uses the stored snapshot and considers both sides of each incident face loop.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The vertex ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepVertexCheck CheckVertex(BrepVertexId vertex, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)vertex.Index >= _vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));

        var pointShells = 0;
        foreach (var shell in _shells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (shell.Vertex == vertex)
                pointShells++;
        }
        var invalidOwnership = pointShells > 1 || pointShells == 1 &&
            Array.Exists(_edges, edge => edge.StartVertex == vertex || edge.EndVertex == vertex);
        return CheckVertexOccurrences(vertex, Enumerable.Range(0, _faces.Length), pointShells != 0,
            invalidOwnership, measureFaceGaps: true, cancellationToken);
    }

    private BrepVertexCheck CheckVertexOccurrences(BrepVertexId vertex, IEnumerable<int> faces, bool inPointShell,
        bool invalidOwnership, bool measureFaceGaps, CancellationToken cancellationToken)
    {
        var local = _vertices[vertex.Index].Tolerance;
        var floor = 2 * Tolerance;
        var limit = local <= MaximumVertexToleranceFactor * WideVertexToleranceRatio * Tolerance
            ? Math.Max(floor, local) : floor;
        var issues = invalidOwnership ? BrepVertexIssues.InvalidOwnership : BrepVertexIssues.None;
        (BrepFaceId Face, BrepFaceVertexUv Projection)? largest = null;
        (BrepFaceUse Side, BrepLoopId Loop, int Index, SurfaceSeamDirections Directions)? missing = null;

        foreach (var i in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            var id = new BrepFaceId(i);
            foreach (var loopId in face.Loops)
            {
                var loop = GetLoop(loopId);
                if (loop.Vertex is { } point)
                {
                    if (point == vertex)
                        CheckOccurrence(id, face, loopId, loop, face.FirstSideIsReversed, 0, checkSector: false);
                    continue;
                }
                for (var j = 0; j < loop.TrimCount; j++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var trim = loop.GetTrim(j);
                    if (trim.Edge is null)
                        continue;
                    ReadOccurrence(false, j);
                    ReadOccurrence(true, loop.TrimCount - 1 - j);
                }

                void ReadOccurrence(bool reversed, int start)
                {
                    if (ReadFaceVertexUse(loop, start, reversed) != vertex)
                        return;
                    var previous = start == 0 ? loop.TrimCount - 1 : start - 1;
                    var arrival = ReadFaceVertexUse(loop, loop.TrimCount - 1 - previous, !reversed);
                    if (arrival != vertex)
                        issues |= BrepVertexIssues.InvalidOwnership;
                    CheckOccurrence(id, face, loopId, loop, reversed, start,
                        face.Plane is null && (face.NurbsForm.IsPeriodic(SurfaceParameterAxis.U) ||
                            face.NurbsForm.IsPeriodic(SurfaceParameterAxis.V)));
                }
            }
        }
        if (largest is { } witness && witness.Projection.Distance > limit)
            issues |= BrepVertexIssues.FaceSupportGap;
        return new(issues, limit, largest, missing);

        void CheckOccurrence(BrepFaceId id, BrepFace face, BrepLoopId loopId, BrepLoop loop, bool reversed,
            int index, bool checkSector)
        {
            if (inPointShell)
                issues |= BrepVertexIssues.InvalidOwnership;
            if (measureFaceGaps)
            {
                if (!TryProjectFaceVertexUse(face, loop, reversed, index, out var foot, cancellationToken))
                    issues |= BrepVertexIssues.UnmeasuredFaceGap;
                else if (largest is null || foot.Distance > largest.Value.Projection.Distance)
                    largest = (id, foot);
            }
            if (!checkSector)
                return;
            var side = new BrepFaceUse(id, reversed);
            if (!TryGetFaceVertexSector(side, loopId, index, out var sector, cancellationToken))
                issues |= BrepVertexIssues.UnmeasuredSector;
            else if (sector.MissingSeams != SurfaceSeamDirections.None)
            {
                issues |= BrepVertexIssues.MissingSectorSeam;
                missing ??= (side, loopId, index, sector.MissingSeams);
            }
        }
    }
}
