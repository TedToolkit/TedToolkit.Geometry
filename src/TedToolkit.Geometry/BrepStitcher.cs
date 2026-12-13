// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmStitch::StitchIntoSolid and StitchIntoShell from USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Reports the topology and measured separations from a boundary stitch.</summary>
/// <param name="Body">The stitched snapshot.</param>
/// <param name="ProducesSolid">Whether the output is a closed manifold solid.</param>
/// <param name="StitchedEdgeCount">The number of boundary edge pairs joined.</param>
/// <param name="MaximumVertexGap">The largest separation between vertices considered coincident.</param>
/// <param name="MaximumEdgeGap">The largest sampled gap for joined curved edges. Straight pairs report their gap through the vertex metric.</param>
public sealed record BrepStitchResult(Brep Body, bool ProducesSolid, int StitchedEdgeCount,
    double MaximumVertexGap, double MaximumEdgeGap)
{
    /// <summary>Checks measured gaps using the stitched-body tolerance limits.</summary>
    /// <param name="cancellationToken">Cancels measurements and clearance proofs.</param>
    /// <returns>The tolerance gap report for the stitched snapshot.</returns>
    public BrepToleranceGapReport CheckToleranceGaps(CancellationToken cancellationToken = default) =>
        Body.CheckToleranceGaps(BrepToleranceScope.Stitched, cancellationToken);
}

/// <summary>Sews coincident edges of B-rep snapshots and assembles their oriented shells.</summary>
public static partial class BrepStitcher
{
    /// <summary>Sews the boundaries in a snapshot and classifies the resulting closed regions.</summary>
    /// <param name="source">The input body.</param>
    /// <param name="modelTolerance">The positive model distance used to start the increasing-tolerance passes.</param>
    /// <returns>The sewn body and stitch diagnostics. Open boundaries can remain in the result.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The sewn faces cannot form consistently oriented shell sides.</exception>
    /// <exception cref="ArithmeticException">The stitch search range exceeds double precision.</exception>
    public static BrepStitchResult IntoSolid(Brep source, double modelTolerance = 1e-5) =>
        IntoSolid([source], modelTolerance);

    /// <summary>Sews the boundaries of one or more snapshots and classifies the resulting closed regions.</summary>
    /// <param name="sources">The bodies to assemble, in the order used to resolve coincident edge representatives.</param>
    /// <param name="modelTolerance">The positive model distance used to start the increasing-tolerance passes.</param>
    /// <returns>The sewn body and stitch diagnostics. Open boundaries can remain in the result.</returns>
    /// <exception cref="ArgumentNullException">A body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The sewn faces cannot form consistently oriented shell sides.</exception>
    /// <exception cref="ArithmeticException">The stitch search range exceeds double precision.</exception>
    public static BrepStitchResult IntoSolid(ReadOnlySpan<Brep> sources, double modelTolerance = 1e-5)
    {
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance) && modelTolerance / 10 > 0))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        var source = Compose(sources);
        var bounds = Bounds3d.Empty;
        foreach (var face in source.Faces)
            foreach (var control in face.Surface.ControlPoints)
                bounds = bounds.Include(control);
        foreach (var vertex in source.Vertices)
            bounds = bounds.Include(vertex.Point);
        var limit = bounds.IsInitial ? 0 : bounds.Size.Length / 200;
        if (!double.IsFinite(limit))
            throw new ArithmeticException("The stitch search range exceeds double precision.");
        return new StitchState(source, true, true).Run(modelTolerance / 10, limit);
    }

    // Prepared openings are sewn at their matching tolerance, before any wider healing passes.
    internal static BrepStitchResult ClosePreparedOpening(Brep retained, Brep fill, double tolerance) =>
        ClosePreparedOpenings([retained, fill], tolerance);

    internal static BrepStitchResult ClosePreparedOpeningWithVertexMap(Brep retained, Brep fill, double tolerance,
        out BrepVertexId[] vertexMap) => new StitchState(Compose([retained, fill]), true, true)
            .Run(tolerance, Math.BitIncrement(tolerance), preserveSourceData: false, out vertexMap);

    internal static BrepStitchResult ClosePreparedOpening(Brep retained, Brep fill, double tolerance, out int[][] edgeOrigins)
    {
        var state = new StitchState(Compose([retained, fill]), true, true, trackOrigins: true);
        var result = state.Run(tolerance, Math.BitIncrement(tolerance), preserveSourceData: true);
        edgeOrigins = state.ReadEdgeOrigins();
        return result;
    }

    internal static BrepStitchResult ClosePreparedOpening(Brep retained, Brep fill, double tolerance,
        ReadOnlySpan<bool> retainedOutwardSenses, CancellationToken cancellationToken, out int[][] edgeOrigins)
    {
        if (retainedOutwardSenses.IsEmpty || retainedOutwardSenses.Length != retained.Faces.Length)
            throw new ArgumentException("The held shell requires an original outward sense for every retained face.",
                nameof(retainedOutwardSenses));
        cancellationToken.ThrowIfCancellationRequested();
        var state = new StitchState(Compose([retained, fill]), true, true, trackOrigins: true,
            retainedOutwardSenses: retainedOutwardSenses.ToArray(), preparedCancellationToken: cancellationToken);
        var result = state.Run(tolerance, Math.BitIncrement(tolerance), preserveSourceData: true);
        edgeOrigins = state.ReadEdgeOrigins();
        return result;
    }

    internal static BrepStitchResult ClosePreparedOpenings(ReadOnlySpan<Brep> sources, double tolerance, bool preserveSourceData = false) =>
        new StitchState(Compose(sources), true, true).Run(tolerance, Math.BitIncrement(tolerance), preserveSourceData);

    /// <summary>Sews the boundaries of a snapshot into oriented shells.</summary>
    /// <param name="source">The input body.</param>
    /// <param name="maximumGap">The finite nonnegative model-space distance allowed between boundaries.</param>
    /// <param name="wellFormed">Whether to reject inconsistent face orientation across the joined edges.</param>
    /// <returns>The sewn body and stitch diagnostics.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The maximum gap is invalid.</exception>
    /// <exception cref="ArgumentException">The joined shell is not orientable and well-formed input was required.</exception>
    public static BrepStitchResult IntoShell(Brep source, double maximumGap, bool wellFormed = true) =>
        IntoShell([source], maximumGap, wellFormed);

    /// <summary>Sews one or more snapshots into oriented shells.</summary>
    /// <param name="sources">The bodies to assemble, in the order used to resolve coincident edge representatives.</param>
    /// <param name="maximumGap">The finite nonnegative model-space distance allowed between boundaries.</param>
    /// <param name="wellFormed">Whether to reject inconsistent face orientation across the joined edges.</param>
    /// <returns>The sewn body and stitch diagnostics.</returns>
    /// <exception cref="ArgumentNullException">A body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The maximum gap is invalid.</exception>
    /// <exception cref="ArgumentException">The joined shell is not orientable and well-formed input was required.</exception>
    public static BrepStitchResult IntoShell(ReadOnlySpan<Brep> sources, double maximumGap, bool wellFormed = true)
    {
        if (!(maximumGap >= 0 && double.IsFinite(maximumGap)))
            throw new ArgumentOutOfRangeException(nameof(maximumGap));
        return new StitchState(Compose(sources), false, wellFormed).Run(maximumGap / 100, maximumGap);
    }

    internal static Brep Compose(ReadOnlySpan<Brep> sources, bool preserveRadialOrder = false)
    {
        if (sources.Length == 1)
        {
            ArgumentNullException.ThrowIfNull(sources[0]);
            return sources[0];
        }

        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        List<BrepEdgeUseReference[]?>? radial = preserveRadialOrder ? [] : null;
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        var shells = new List<BrepShell>();
        var regions = new List<BrepRegion> { null! };
        var exterior = new List<BrepShellId>();
        var bodyTolerance = sources.IsEmpty ? Brep.DefaultTolerance : 0;
        foreach (var body in sources)
        {
            ArgumentNullException.ThrowIfNull(body);
            bodyTolerance = Math.Max(bodyTolerance, body.Tolerance);
            var vertexOffset = vertices.Count;
            var edgeOffset = edges.Count;
            var loopOffset = loops.Count;
            var faceOffset = faces.Count;
            var shellOffset = shells.Count;
            var regionMap = new BrepRegionId[body.Regions.Length];
            vertices.AddRange(body.Vertices);
            for (var i = 0; i < body.Edges.Length; i++)
            {
                var edge = body.Edges[i];
                edges.Add(edge with { StartVertex = MapVertex(edge.StartVertex), EndVertex = MapVertex(edge.EndVertex) });
                if (radial is not null)
                    radial.Add(body.GetAuthoredRadialUses(i) is { } uses
                        ? Array.ConvertAll(uses, use => use with { Face = new(faceOffset + use.Face.Index) }) : null);
            }
            foreach (var loop in body.Loops)
            {
                var trims = new BrepTrim[loop.TrimCount];
                for (var i = 0; i < trims.Length; i++)
                {
                    var trim = loop.GetTrim(i);
                    trims[i] = trim.Edge is { } edge ? trim with { Edge = new BrepEdgeId(edgeOffset + edge.Index) } :
                        trim with { SingularVertex = MapVertex(trim.SingularVertex) };
                }
                loops.Add(new(trims, MapVertex(loop.Vertex)));
            }
            foreach (var face in body.Faces)
                faces.Add(face.WithLoops(face.Loops.ToArray().Select(id => new BrepLoopId(loopOffset + id.Index)).ToArray()));
            for (var i = 0; i < regionMap.Length; i++)
            {
                var region = body.Regions[i];
                var ids = region.Shells.ToArray().Select(id => new BrepShellId(shellOffset + id.Index)).ToArray();
                if (region.IsExterior)
                    exterior.AddRange(ids);
                else
                {
                    regionMap[i] = new(regions.Count);
                    regions.Add(new(false, ids, region.IsVoid));
                }
            }
            foreach (var shell in body.Shells)
                shells.Add(new(regionMap[shell.Region.Index],
                    shell.Faces.ToArray().Select(use => use with { Face = new BrepFaceId(faceOffset + use.Face.Index) }).ToArray(),
                    shell.WireEdges.ToArray().Select(id => new BrepEdgeId(edgeOffset + id.Index)).ToArray(), MapVertex(shell.Vertex),
                    shell.AuthoredFaces.Length));

            BrepVertexId? MapVertex(BrepVertexId? id) =>
                id is { } vertex ? new(vertexOffset + vertex.Index) : null;
        }
        regions[0] = new(true, exterior.ToArray());
        return new(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells.ToArray(), regions.ToArray(),
            radial?.ToArray(), tolerance: bodyTolerance);
    }
}
