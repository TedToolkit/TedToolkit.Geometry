// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's faceted mesh reconstruction and body assembly. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Reconstructs a planar-faced B-rep whose sealed boundary follows the source triangle mesh.</summary>
    /// <param name="mesh">The indexed source triangles in model units. Coincident positions are welded before reconstruction.</param>
    /// <param name="tolerance">The input welding tolerance control, from 1e-6 through 1, in model units.</param>
    /// <param name="body">The reconstructed body on success. Coplanar triangles share a face, while boundary subdivisions are retained.</param>
    /// <param name="refusal">The input or reconstruction failure, or <see cref="FacetReconstructionRefusalRecord.None"/>.</param>
    /// <param name="cancellationToken">A token that may cancel reconstruction.</param>
    /// <returns>True when a valid manifold solid preserves the enclosed source volume.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="mesh"/> is null.</exception>
    /// <exception cref="OperationCanceledException"><paramref name="cancellationToken"/> is canceled.</exception>
    public static bool TryReconstructFacetedMesh(FacetMeshRecord mesh, double tolerance,
        [NotNullWhen(true)] out BrepRecord? body, out FacetReconstructionRefusalRecord refusal,
        CancellationToken cancellationToken = default)
    {
        body = null;
        ArgumentNullException.ThrowIfNull(mesh);
        cancellationToken.ThrowIfCancellationRequested();
        refusal = (FacetReconstructionRefusalRecord)FacetReconstructionInput.Prepare(ReadShell(mesh), tolerance,
            out var prepared, out _);
        if (refusal != FacetReconstructionRefusalRecord.None)
            return false;
        return TryCreateFacetedSolid(prepared, out body, out refusal, cancellationToken);
    }

    private static bool TryCreateFacetedSolid(FacetShellData prepared, [NotNullWhen(true)] out BrepRecord? body,
        out FacetReconstructionRefusalRecord refusal, CancellationToken cancellationToken)
    {
        body = null;
        var faceted = FacetReconstruction.Build(prepared, cancellationToken);
        refusal = FacetReconstructionRefusalRecord.FacetedTopology;
        if (faceted is null || WriteFacetedBody(faceted) is not { } candidate || !IsValidFacetedBody(candidate))
            return false;
        refusal = FacetReconstructionRefusalRecord.VolumeMismatch;
        if (!BrepOperations.TryGetFacetedVolume(candidate, out var volume) || volume <= 0 ||
            Math.Abs(volume - faceted.SourceVolume) > faceted.VolumeAllowance)
            return false;
        refusal = FacetReconstructionRefusalRecord.None;
        body = candidate;
        return true;
    }

    private static bool IsValidFacetedBody(BrepRecord body)
    {
        try
        {
            body.ValidateTopology(requireMatchingTrimParameters: true);
            return BrepConverter.ToKernel(body).IsManifoldSolid;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    private static BrepRecord? WriteFacetedBody(ReconstructedFacets source)
    {
        const double topologyTolerance = 5e-7;
        ImmutableArray<double> unitKnots = [0, 0, 1, 1];
        var vertices = new List<VertexRecord>();
        var edges = new List<EdgeRecord>();
        var loops = new List<LoopRecord>();
        var vertexIndices = new Dictionary<uint, int>();
        var edgeIndices = new Dictionary<(uint, uint), int>();
        var faces = ImmutableArray.CreateBuilder<FaceRecord>(source.Faces.Length);
        foreach (var face in source.Faces)
        {
            var minX = double.PositiveInfinity;
            var maxX = double.NegativeInfinity;
            var minY = double.PositiveInfinity;
            var maxY = double.NegativeInfinity;
            var faceLoops = ImmutableArray.CreateBuilder<int>(face.Loops.Length);
            foreach (var ring in face.Loops)
            {
                var corners = new Coordinate2[ring.Length];
                for (var i = 0; i < ring.Length; i++)
                {
                    var direction = source.Points[ring[i]].OffsetFrom(face.Origin);
                    var u = direction.Dot(face.AxisU);
                    var v = direction.Dot(face.AxisV);
                    minX = Math.Min(minX, u);
                    maxX = Math.Max(maxX, u);
                    minY = Math.Min(minY, v);
                    maxY = Math.Max(maxY, v);
                    corners[i] = new(u, v);
                }
                var trims = ImmutableArray.CreateBuilder<TrimRecord>(ring.Length);
                for (var i = 0; i < ring.Length; i++)
                {
                    var j = (i + 1) % ring.Length;
                    var (a, b) = (ring[i], ring[j]);
                    var key = a < b ? (a, b) : (b, a);
                    if (!edgeIndices.TryGetValue(key, out var id))
                    {
                        id = edges.Count;
                        edgeIndices.Add(key, id);
                        edges.Add(new(new SegmentRecord(Write(source.Points[key.Item1]), Write(source.Points[key.Item2])),
                            0, 1, VertexAt(key.Item1), VertexAt(key.Item2), false, null) { Tolerance = topologyTolerance });
                    }
                    var reversed = a > b;
                    var controls = reversed ? ImmutableArray.Create(corners[j], corners[i]) : ImmutableArray.Create(corners[i], corners[j]);
                    trims.Add(new(id, null, reversed, new SplineCurve2dRecord(1, controls, unitKnots)));
                }
                faceLoops.Add(loops.Count);
                loops.Add(new(trims.MoveToImmutable()));
            }
            if (!(minX < maxX && minY < maxY))
                return null;
            var chart = new PlaneSurfaceRecord(Write(face.Origin), Write(face.AxisU.AsPoint()), Write(face.AxisV.AsPoint()));
            faces.Add(FaceRecord.FromPlane(chart, new(minX, minY, maxX, maxY), faceLoops.MoveToImmutable()) with
            {
                Tolerance = topologyTolerance,
            });
        }
        // Material shell uses point into the solid. The source face charts follow the outward triangle winding.
        var shells = source.Shells.Select(faces => new ShellRecord([.. faces.Select(id => new FaceUseRecord(id, true))], []));
        var regions = new List<RegionRecord> { new(true, false, [.. source.Regions[0].Select(id => new ShellUseRecord(id, true))]) };
        foreach (var material in source.Regions.Skip(1))
        {
            regions.Add(new(false, false, [.. material.Select(id => new ShellUseRecord(id, false))]));
            foreach (var cavity in material.AsSpan(1))
                regions.Add(new(false, true, [new(cavity, true)]));
        }
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [.. loops], faces.MoveToImmutable(), [.. shells], [.. regions])
        {
            Tolerance = topologyTolerance,
        };

        int VertexAt(uint index)
        {
            if (vertexIndices.TryGetValue(index, out var existing))
                return existing;
            var id = vertices.Count;
            vertices.Add(new(Write(source.Points[index]), null) { Tolerance = topologyTolerance });
            vertexIndices.Add(index, id);
            return id;
        }
    }
}
