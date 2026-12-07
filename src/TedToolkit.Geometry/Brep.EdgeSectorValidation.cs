// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts edge-use tests 8–10 and 27 in topology/brep/validation/assert_valid/edge.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents consistency findings on the two oriented sides of a radial sector.</summary>
[Flags]
public enum BrepEdgeSectorIssues
{
    /// <summary>The measured sector passed each check.</summary>
    None = 0,
    /// <summary>The two face sides do not belong to the same shell, or a side has ambiguous shell ownership.</summary>
    ShellMismatch = 1,
    /// <summary>A tangent sector has opposing face normals.</summary>
    OpposedTangentNormals = 2,
    /// <summary>A non-tangent sector's normals do not point consistently into the sector.</summary>
    InconsistentCreaseNormals = 4,
    /// <summary>Boundary positions differ by at least the edge tolerance.</summary>
    SeparatedSamples = 8,
    /// <summary>The partner, tangency or a boundary frame could not be determined.</summary>
    Unmeasured = 16,
}

/// <summary>Represents one radial sector's sides, findings and measured witnesses.</summary>
/// <param name="Occurrence">The boundary occurrence with increasing spatial edge parameter.</param>
/// <param name="Partner">The occurrence bounding the other side with decreasing spatial edge parameter.</param>
/// <param name="Issues">The combined findings.</param>
/// <param name="IsTangent">The five-site tangency decision when measured.</param>
/// <param name="NormalDot">The two oriented unit normals' dot product at the check site.</param>
/// <param name="OrientationProduct">The dot product of the binormal cross product and the normal cross product.</param>
/// <param name="SampleGap">The distance between the two boundary positions in model units.</param>
public readonly record struct BrepEdgeSectorCheck(BrepEdgeUseReference Occurrence, BrepEdgeUseReference Partner,
    BrepEdgeSectorIssues Issues, bool? IsTangent = null, double? NormalDot = null, double? OrientationProduct = null,
    double? SampleGap = null);

public sealed partial class Brep
{
    /// <summary>Checks shell ownership and oriented geometry across all radial sectors at an edge.</summary>
    /// <param name="edge">The spatial edge in this snapshot.</param>
    /// <param name="cancellationToken">Cancels the shell, tangency and frame scans.</param>
    /// <returns>The sector findings in radial cycle order, or an empty array for an edge with fewer than two face occurrences.</returns>
    /// <remarks>Boundary frames use fraction 0.456 of the spatial interval. Tangency is tested at five stations
    /// with a five-degree allowance. A zero-tolerance edge accepts identical boundary positions.
    /// Missing trims are evaluated by projection without changing the body.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepEdgeSectorCheck[] CheckEdgeRadialSectors(BrepEdgeId edge, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireEdgeForQuery(edge);
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length < 2)
            return [];
        var owners = ReadSectorShellOwners(uses, cancellationToken);
        return CheckEdgeRadialSectors(entity, uses, side => owners.GetValueOrDefault(side, -1), cancellationToken);
    }

    private BrepEdgeSectorCheck[] CheckEdgeRadialSectors(BrepEdge entity, ReadOnlySpan<BrepEdgeUseReference> uses,
        Func<BrepFaceUse, int> getOwner, CancellationToken cancellationToken)
    {
        if (uses.Length < 2)
            return [];
        var parameter = entity.Interval.Evaluate(.456);
        var results = new BrepEdgeSectorCheck[uses.Length];
        for (var i = 0; i < uses.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var occurrence = uses[i];
            var side = new BrepFaceUse(occurrence.Face, occurrence.IsUpper);
            // The native Record's radial cycle starts on the opposite use. The increasing
            // use pairs with the decreasing use at the next recorded occurrence.
            var neighbor = uses[(i + 1) % uses.Length];
            var otherSide = new BrepFaceUse(neighbor.Face, !neighbor.IsUpper);
            var firstOwner = getOwner(side);
            var issues = firstOwner >= 0 && firstOwner == getOwner(otherSide)
                ? BrepEdgeSectorIssues.None : BrepEdgeSectorIssues.ShellMismatch;
            if (!double.IsFinite(parameter) || entity.Curve is null)
            {
                results[i] = new(occurrence, neighbor, issues | BrepEdgeSectorIssues.Unmeasured);
                continue;
            }
            try
            {
                if (!TryGetEdgeUseBinormal(occurrence, parameter, side, out var first, projectWhenTrimMissing: true) ||
                    !TryGetEdgeUseBinormal(neighbor, parameter, otherSide, out var second, projectWhenTrimMissing: true))
                {
                    results[i] = new(occurrence, neighbor, issues | BrepEdgeSectorIssues.Unmeasured);
                    continue;
                }

                var dot = first.FaceNormal.Dot(second.FaceNormal);
                var orientation = first.Binormal.Cross(second.Binormal).Dot(first.FaceNormal.Cross(second.FaceNormal));
                var gap = first.Point.OffsetFrom(second.Point).Length;
                var tangent = MeasureRadialSectorTangency(occurrence, side, neighbor, otherSide, entity, 5 * Math.PI / 180,
                    coincidenceTest: false, projectWhenTrimMissing: true, cancellationToken);
                if (tangent is null || !double.IsFinite(gap))
                    issues |= BrepEdgeSectorIssues.Unmeasured;
                if (tangent is true && dot <= -BinormalEffectiveZero)
                    issues |= BrepEdgeSectorIssues.OpposedTangentNormals;
                if (tangent is false && orientation >= BinormalEffectiveZero)
                    issues |= BrepEdgeSectorIssues.InconsistentCreaseNormals;
                if (double.IsFinite(gap) && (entity.Tolerance == 0 ? gap > 0 : gap >= entity.Tolerance))
                    issues |= BrepEdgeSectorIssues.SeparatedSamples;
                results[i] = new(occurrence, neighbor, issues, tangent, dot, orientation, double.IsFinite(gap) ? gap : null);
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                results[i] = new(occurrence, neighbor, issues | BrepEdgeSectorIssues.Unmeasured);
            }
        }
        return results;
    }

    private Dictionary<BrepFaceUse, int> ReadSectorShellOwners(ReadOnlySpan<BrepEdgeUseReference> uses,
        CancellationToken cancellationToken)
    {
        var faces = new HashSet<BrepFaceId>();
        foreach (var use in uses)
            faces.Add(use.Face);
        var owners = new Dictionary<BrepFaceUse, int>();
        for (var i = 0; i < _shells.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var side in _shells[i].Faces)
                if (faces.Contains(side.Face) && !owners.TryAdd(side, i))
                    owners[side] = -1;
        }
        return owners;
    }
}
