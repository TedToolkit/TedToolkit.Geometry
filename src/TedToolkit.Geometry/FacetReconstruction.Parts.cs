// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's bounded shoulder decomposition in mesh_reconstruction/parts.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetReconstruction
{
    private const int MaximumCutAttempts = 24;
    private const int MaximumCutDepth = 8;
    private const int MaximumCutComponents = 32;
    private const int MaximumAnalyticFaces = 256;

    internal static Brep? TryShoulderDecomposition(FacetShellData mesh, double tolerance, CancellationToken cancellationToken)
    {
        var attempts = 0;
        return RecoverCutParts(mesh, mesh, tolerance, [], [], ref attempts, cancellationToken);
    }

    private static Brep? RecoverCutParts(FacetShellData mesh, FacetShellData source, double tolerance, Vector3d[] shoulders,
        Dictionary<(long, long, long), SectionCircle[]> hints, ref int attempts, CancellationToken cancellationToken)
    {
        if (shoulders.Length > MaximumCutDepth || attempts >= MaximumCutAttempts)
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        var size = FacetReconstructionInput.Size(mesh.Points);
        var epsilon = FacetReconstructionInput.WeldingTolerance(size, tolerance);
        FacetReconstructionInput.ClassifyAxes(mesh, out var rawAxes, requireAllNormals: false);
        var adjusted = new List<FacetReconstructionAxis>();
        foreach (var axis in rawAxes.Take(16))
            if (AlignWithShoulders(axis.Direction, shoulders, size, epsilon) is { } direction)
                adjusted.Add(axis with { Direction = direction });
        var axes = adjusted.ToArray();
        var straight = TryHintedDirections(mesh, source, axes, tolerance, hints, cancellationToken);
        if (straight is null && shoulders.Length > 0)
            straight = TryExtrusion(mesh, axes, tolerance, cancellationToken);
        if (straight is not null)
            return straight.Faces.Length <= MaximumAnalyticFaces ? straight : null;
        var original = SignedMeshVolume(mesh);
        if (!(original > 0 && double.IsFinite(original)))
            return null;
        foreach (var cut in FindShoulders(mesh, axes, epsilon))
        {
            if (attempts >= MaximumCutAttempts)
                break;
            attempts++;
            if (CutAtShoulder(mesh, cut, false, epsilon, cancellationToken) is not { } below ||
                CutAtShoulder(mesh, cut, true, epsilon, cancellationToken) is not { } above)
                continue;
            var lower = CutComponents(below);
            var upper = CutComponents(above);
            if (lower is null || upper is null || lower.Length + upper.Length > MaximumCutComponents)
                continue;
            FacetShellData[] pieces = [.. lower, .. upper];
            var combinedVolume = pieces.Sum(SignedMeshVolume);
            if (Math.Abs(combinedVolume - original) > epsilon * size * size * 10)
                continue;
            var recovered = new List<Brep>();
            var count = 0;
            Vector3d[] childShoulders = [.. shoulders, cut.Axis];
            foreach (var piece in pieces)
            {
                if (RecoverCutParts(piece, source, tolerance, childShoulders, hints, ref attempts, cancellationToken) is not { } part)
                    break;
                count += part.Faces.Length;
                if (count > MaximumAnalyticFaces)
                    break;
                recovered.Add(part);
            }
            if (recovered.Count == pieces.Length && UniteShoulderParts(recovered, original, 4 * size * size * tolerance, cancellationToken) is { } united)
                return united;
        }
        return null;
    }

    private static Brep? UniteShoulderParts(List<Brep> parts, double original, double allowance, CancellationToken cancellationToken)
    {
        try
        {
            var body = parts[0];
            for (var i = 1; i < parts.Count; i++)
                body = Brep.Boolean(body, parts[i], BrepBooleanOperation.Union, cancellationToken: cancellationToken);
            if (!body.IsManifoldSolid)
                return null;
            var volume = body.GetVolume(1e-7);
            return double.IsFinite(volume) && volume > 0 && Math.Abs(volume - original) <= allowance
                ? body.WithCertifiedSweepSupports()
                : null;
        }
        catch (Exception error) when (error is NotSupportedException or InvalidOperationException or ArithmeticException)
        {
            return null;
        }
    }

    private static FacetShellData[]? CutComponents(FacetShellData mesh)
    {
        var owners = IndexDirectedSides(mesh.Triangles);
        var queue = new Queue<int>();
        var seen = new bool[mesh.Triangles.Length];
        var result = new List<FacetShellData>();
        Span<int> neighbors = stackalloc int[3];
        for (var seed = 0; seed < mesh.Triangles.Length; seed++)
        {
            if (seen[seed])
                continue;
            if (result.Count >= MaximumCutComponents)
                return null;
            var points = new List<Point3d>();
            var triangles = new List<(uint A, uint B, uint C)>();
            var vertices = new Dictionary<uint, uint>();
            seen[seed] = true;
            queue.Enqueue(seed);
            while (queue.TryDequeue(out var i))
            {
                var (a, b, c) = mesh.Triangles[i];
                triangles.Add((Map(a), Map(b), Map(c)));
                GetNeighbors((a, b, c), owners, neighbors);
                foreach (var other in neighbors)
                {
                    if (seen[other])
                        continue;
                    seen[other] = true;
                    queue.Enqueue(other);
                }
            }
            result.Add(new([.. points], [.. triangles]));

            uint Map(uint key)
            {
                if (vertices.TryGetValue(key, out var id))
                    return id;
                id = (uint)points.Count;
                vertices.Add(key, id);
                points.Add(mesh.Points[key]);
                return id;
            }
        }
        return [.. result];
    }

    private static double SignedMeshVolume(FacetShellData mesh) =>
        FacetSourceMesh.Measure(mesh.Points, mesh.Triangles, 1_000).SignedVolume;
}
