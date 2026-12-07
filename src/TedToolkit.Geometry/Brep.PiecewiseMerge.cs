// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts boolean/api_brep.rs::piecewise_merge and the imprint/selection stages
// in boolean/merge/p3.rs and boolean/merge/p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Imprints and merges pieces from a second B-rep while retaining internal interfaces.</summary>
    /// <param name="first">The receiving snapshot.</param>
    /// <param name="second">The contributing snapshot.</param>
    /// <param name="mergeAsSheets">Merges the contributing faces as separate pieces. Material from the
    /// contributor is retained when an individual piece already encloses a material region.</param>
    /// <param name="tolerance">The finite positive model-space sewing tolerance, or the larger operand tolerance.</param>
    /// <param name="cancellationToken">Cancels the imprint, face selection, or region assembly.</param>
    /// <returns>The merged body and the second body with the common sections imprinted.</returns>
    /// <remarks>Supports affine planar and transverse spline face imprints, free wires, and isolated points.
    /// Internal face fragments are preserved and a shared fragment is represented once. A face-free
    /// contributor imprints its contacts without transferring independent topology. The inputs are immutable.</remarks>
    /// <exception cref="ArgumentNullException">An operand is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A contact geometry or its imprint is unsupported.</exception>
    /// <exception cref="InvalidOperationException">A shell or material region cannot be classified.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static (Brep Result, Brep ImprintedSecond) MergePiecewise(Brep first, Brep second, bool mergeAsSheets = false,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (tolerance is { } requested && !(requested > 0 && double.IsFinite(requested)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        if (second.HasNoTopology())
            return (first, second);
        var zone = tolerance ?? Math.Max(first.Tolerance, second.Tolerance);
        if (zone == 0)
            zone = DefaultTolerance;
        if (HasUnattachedTopology(first) || HasUnattachedTopology(second))
            return MergePiecewiseWithWires(first, second, mergeAsSheets, zone, cancellationToken);
        return MergePiecewiseFaces(first, second, mergeAsSheets, zone, cancellationToken);
    }

    private static (Brep Result, Brep ImprintedSecond) MergePiecewiseFaces(Brep first, Brep second, bool mergeAsSheets,
        double zone, CancellationToken cancellationToken)
    {
        if (second._faces.Length == 0)
            return (first, second);
        var (left, right, keep, pointPairs) = ImprintPiecewiseOperands(first, second, mergeAsSheets, zone, cancellationToken);
        var combined = left;
        var gluedPoints = new List<(BrepVertexId, BrepVertexId)>();
        if (Array.IndexOf(keep, true) >= 0)
        {
            var retained = BrepStitcher.KeepFaces(right, keep, out _, out var vertices, keepRadialOrder: true);
            foreach (var pair in pointPairs)
                if (vertices.TryGetValue(pair.Second, out var mate))
                    gluedPoints.Add((pair.First, new(left._vertices.Length + mate.Index)));
            combined = BrepStitcher.SewSweepOutline([left, retained], zone, [.. gluedPoints]);
        }
        var secondMaterial = mergeAsSheets ? ReadIndependentFaceMaterial(second) : second;
        var result = combined.AssemblePiecewiseRegions(first, secondMaterial, zone, cancellationToken)
            .MatchSewnTrimIntervals(0, cancellationToken, makePortable: true);
        return (gluedPoints.Count == 0 ? result : BrepStitcher.JoinShellsAtSharedVertices(result), right);
    }

    private static Brep? ReadIndependentFaceMaterial(Brep body)
    {
        var keep = new bool[body._faces.Length];
        foreach (var region in body._regions)
        {
            if (region.IsVoid || region.Shells.Length != 1)
                continue;
            var shell = body.GetShell(region.Shells[0]);
            if (shell.Faces.Length != 1)
                continue;
            var id = shell.Faces[0].Face;
            if (body.GetFaceEdgeIds(id).All(edge => body.GetRadialEdgeUses(edge).Length == 2))
                keep[id.Index] = true;
        }
        var count = keep.Count(value => value);
        return count == 0 ? null : count == keep.Length ? body :
            BrepStitcher.KeepFaces(body, keep, out _, out _, keepRadialOrder: true);
    }

    private static bool HasUnattachedTopology(Brep operand) =>
        operand._shells.Any(shell => !shell.WireEdges.IsEmpty || shell.Vertex.HasValue);
}
