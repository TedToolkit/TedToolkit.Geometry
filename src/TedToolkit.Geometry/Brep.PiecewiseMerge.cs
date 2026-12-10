// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts boolean/api_brep.rs::piecewise_merge and the imprint/selection stages
// in boolean/merge/p3.rs and boolean/merge/p4.rs.
// Tracks stage face copies as in primitive/primitive_creation/model/merge.rs.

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
        var (result, imprinted, _, _) = MergePiecewiseCore(first, second, mergeAsSheets, tolerance, cancellationToken,
            includeFaceSources: false);
        return (result, imprinted);
    }

    /// <summary>Imprints and merges two bodies and identifies the input face behind each output face.</summary>
    /// <param name="first">The receiving snapshot.</param>
    /// <param name="second">The contributing snapshot.</param>
    /// <param name="mergeAsSheets">Treats each contributing face as a separate piece.</param>
    /// <param name="tolerance">The finite positive model-space sewing tolerance, or the larger operand tolerance.</param>
    /// <param name="cancellationToken">Cancels the imprint, face selection, or region assembly.</param>
    /// <returns>The merged and separately imprinted bodies and one source per face, in each body's face order.
    /// A result source identifies its operand using <c>FromSecond</c>; imprinted sources index the second input.</returns>
    /// <remarks>Every fragment identifies the same original face after subsequent splits. If the merge retains one
    /// coincident fragment, its source is the operand fragment that survives. Independent wire and point shells are unsupported.</remarks>
    /// <inheritdoc cref="MergePiecewise" path="/exception"/>
    public static (Brep Result, Brep ImprintedSecond, (bool FromSecond, BrepFaceId Face)[] ResultFaceSources,
        BrepFaceId[] ImprintedSecondFaceSources) MergePiecewiseWithFaceSources(Brep first, Brep second, bool mergeAsSheets = false,
        double? tolerance = null, CancellationToken cancellationToken = default) =>
        MergePiecewiseCore(first, second, mergeAsSheets, tolerance, cancellationToken, includeFaceSources: true);

    private static (Brep Result, Brep ImprintedSecond, (bool FromSecond, BrepFaceId Face)[] ResultFaceSources,
        BrepFaceId[] ImprintedSecondFaceSources) MergePiecewiseCore(Brep first, Brep second, bool mergeAsSheets, double? tolerance,
        CancellationToken cancellationToken, bool includeFaceSources)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (tolerance is { } requested && !(requested > 0 && double.IsFinite(requested)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        cancellationToken.ThrowIfCancellationRequested();
        var hasUnattached = HasUnattachedTopology(first) || HasUnattachedTopology(second);
        if (includeFaceSources && hasUnattached)
            throw new NotSupportedException("Face sources are unavailable when a piecewise operand has an independent wire or point shell.");
        if (second.HasNoTopology())
            return (first, second, ReadUnchangedSources(first, includeFaceSources), []);
        var zone = tolerance ?? Math.Max(first.Tolerance, second.Tolerance);
        if (zone == 0)
            zone = DefaultTolerance;
        if (hasUnattached)
        {
            var (merged, imprinted) = MergePiecewiseWithWires(first, second, mergeAsSheets, zone, cancellationToken);
            return (merged, imprinted, [], []);
        }
        return MergePiecewiseFaces(first, second, mergeAsSheets, zone, cancellationToken, includeFaceSources);
    }

    private static (Brep Result, Brep ImprintedSecond) MergePiecewiseFaces(Brep first, Brep second, bool mergeAsSheets,
        double zone, CancellationToken cancellationToken)
    {
        var (result, imprinted, _, _) = MergePiecewiseFaces(first, second, mergeAsSheets, zone, cancellationToken,
            includeFaceSources: false);
        return (result, imprinted);
    }

    private static (Brep Result, Brep ImprintedSecond, (bool FromSecond, BrepFaceId Face)[] ResultFaceSources,
        BrepFaceId[] ImprintedSecondFaceSources) MergePiecewiseFaces(Brep first, Brep second, bool mergeAsSheets,
        double zone, CancellationToken cancellationToken, bool includeFaceSources)
    {
        if (second._faces.Length == 0)
            return (first, second, ReadUnchangedSources(first, includeFaceSources), []);
        var (left, right, keep, pointPairs, sources) = ImprintPiecewiseOperands(first, second, mergeAsSheets, zone, cancellationToken,
            includeFaceSources);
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
        if (gluedPoints.Count != 0)
            result = BrepStitcher.JoinShellsAtSharedVertices(result);
        if (sources is not { } origins)
            return (result, right, [], []);

        // The receiving faces keep their IDs. The retained contributors are compacted in
        // index order, appended, and sewn without changing that face order.
        var resultSources = new List<(bool FromSecond, BrepFaceId Face)>(result._faces.Length);
        resultSources.AddRange(origins.First.Select(static face => (false, face)));
        for (var index = 0; index < keep.Length; index++)
            if (keep[index])
                resultSources.Add((true, origins.Second[index]));
        if (resultSources.Count != result._faces.Length || origins.Second.Length != right._faces.Length)
            throw new InvalidOperationException("The merged faces do not match the piecewise source map.");
        return (result, right, resultSources.ToArray(), origins.Second);
    }

    private static (bool FromSecond, BrepFaceId Face)[] ReadUnchangedSources(Brep body, bool includeFaceSources) =>
        includeFaceSources ? Enumerable.Range(0, body._faces.Length).Select(index => (false, new BrepFaceId(index))).ToArray() : [];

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
