// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sweep/topology_sweep/engine.rs::sweep_whole and move_back_faces.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Sweeps the exterior topology of a planar B-rep along a translation.</summary>
    /// <param name="displacement">The finite translation from the start to the end.</param>
    /// <param name="body">The sewn body on success. It can contain non-manifold surface topology.</param>
    /// <param name="cancellationToken">Cancels outline detection and face or wall construction.</param>
    /// <returns>True when the existing outline supplies regular swept walls and the end faces sew successfully.</returns>
    /// <remarks>Faces require planar affine supports. Swept wires and sheets participate in the union of the
    /// output topology. Faces connected across edges outside the outline move together to the far end.
    /// A group with free boundary edges can retain faces at both ends. Grazing directions can produce
    /// overlapping sheets for which closed-shell validation is unavailable.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The translation is nonfinite.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TrySweepPlanarBody(Vector3d displacement, [NotNullWhen(true)] out Brep? body,
        CancellationToken cancellationToken = default) =>
        TrySweepBody(displacement, planarOnly: true, merge: false, out body, cancellationToken);

    /// <summary>Sweeps a B-rep's exterior topology along a translation, including interior face silhouettes.</summary>
    /// <param name="displacement">The finite translation from the start to the end.</param>
    /// <param name="body">The sewn body on success. It can contain non-manifold surface topology.</param>
    /// <param name="cancellationToken">Cancels silhouette discovery, topology edits or wall construction.</param>
    /// <returns>True when the outline, wall and end topology can be constructed.</returns>
    /// <remarks>Faces with regular interior contours are split before the back faces move. Supported spline charts
    /// use bounded contour tracing. Recognized spheres and cylinders use sections through their center or axis.
    /// Intersecting sheet pieces require supported transverse sections or an affine planar trim arrangement.
    /// Completely covered, coincident ruled sheets can be absorbed using their trim extents.
    /// A cylindrical sheet can be clipped where it overlaps the starting side of a swept sphere.
    /// Standalone rails are clipped against the swept faces.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The translation is nonfinite.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TrySweepBody(Vector3d displacement, [NotNullWhen(true)] out Brep? body,
        CancellationToken cancellationToken = default) =>
        TrySweepBody(displacement, planarOnly: false, merge: false, out body, cancellationToken);

    /// <summary>Sweeps the exterior topology of this B-rep using the specified merge policy.</summary>
    /// <param name="displacement">The finite translation from the start to the end.</param>
    /// <param name="merge">Whether to imprint and piecewise-merge the generated wall faces into the end faces.</param>
    /// <param name="body">The swept snapshot on success.</param>
    /// <param name="cancellationToken">Cancels sweep construction and merge.</param>
    /// <returns>True when the swept topology was constructed and joined.</returns>
    /// <remarks>Piecewise merge retains the wall interfaces. An enclosed region formed by individual sheets is void.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The translation is nonfinite.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TrySweepBody(Vector3d displacement, bool merge, [NotNullWhen(true)] out Brep? body,
        CancellationToken cancellationToken = default) =>
        TrySweepBody(displacement, planarOnly: false, merge, out body, cancellationToken);

    private bool TrySweepBody(Vector3d displacement, bool planarOnly, bool merge, [NotNullWhen(true)] out Brep? body,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        body = null;
        if (!displacement.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(displacement));
        if (!displacement.TryGetLengthAndDirection(out var length, out var direction) ||
            !double.IsFinite(length) || length < 2 * Tolerance)
            return false;
        var (natural, reversed) = ReadExteriorSweepSides();
        var exterior = new bool[_faces.Length];
        for (var i = 0; i < exterior.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            exterior[i] = natural[i] || reversed[i];
            var face = _faces[i];
            if (exterior[i] && (face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                    planarOnly && !TryGetPrismPlane(face, out _, out _)))
                return false;
        }

        try
        {
            if (!TrySweepFreeTopology(displacement, merge, out var free, cancellationToken))
                return false;
            var scene = BrepStitcher.KeepFaces(this, exterior, out _, out _, keepRadialOrder: true, keepWires: false);
            if (scene._faces.Length == 0)
            {
                body = free;
                return body is not null;
            }
            var sphericalMerge = merge && scene.HasClosedSphericalSweepBoundary();
            BrepEdgeId[] outline;
            if (planarOnly)
                outline = scene.GetSweepSilhouetteEdges(direction, cancellationToken);
            else if (!scene.TryPrepareSweepSilhouettes(direction, out scene, out outline, cancellationToken))
                return false;
            if (outline.Length == 0 ||
                !scene.TryPartitionSweepFaces(outline, direction, cancellationToken, out var back, out var front))
                return false;

            var pieces = new List<Brep>(outline.Length + 2)
            {
                scene.CopySweepFaceGroup(front),
                scene.CopySweepFaceGroup(back).Translate(displacement)
            };
            foreach (var edge in outline)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!scene.TryTranslateEdgeAsSheet(edge, displacement, out var wall, cancellationToken))
                    return false;
                pieces.Add(wall.Sheet);
            }
            if (merge && !sphericalMerge)
            {
                var ends = BrepStitcher.Compose([pieces[0], pieces[1]], preserveRadialOrder: true);
                var side = BrepStitcher.Compose(pieces.Skip(2).ToArray(), preserveRadialOrder: true);
                var merged = MergePiecewise(ends, side, mergeAsSheets: true, Tolerance, cancellationToken).Result;
                body = free is null ? merged : MergeSweptFreeTopology(merged, free, direction, cancellationToken);
                return true;
            }
            var sewn = BrepStitcher.SewSweepOutline(pieces.ToArray(), Tolerance);
            cancellationToken.ThrowIfCancellationRequested();
            var walls = Enumerable.Range(front.Count(keep => keep) + back.Count(keep => keep), outline.Length)
                .Select(index => new BrepFaceId(index)).ToArray();
            var faces = sewn.RegularizeTranslatedSweep(walls, cancellationToken).MatchSewnTrimIntervals(0, cancellationToken);
            if (sphericalMerge)
            {
                // The capsule caps and the ruled wall meet on the outline rims. Their piecewise
                // merge encloses a void because the ends and wall contribute sheets.
                if (!faces.IsManifoldSolid)
                    return false;
                var regions = faces._regions.Select(region => new BrepRegion(region.IsExterior, region.Shells.ToArray(), isVoid: true)).ToArray();
                faces = new(faces._vertices, faces._edges, faces._loops, faces._faces, faces._shells, regions,
                    faces._authoredRadialUses, tolerance: faces.Tolerance);
            }
            body = free is null ? faces : MergeSweptFreeTopology(faces, free, direction, cancellationToken);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool HasClosedSphericalSweepBoundary() => _faces.Length == 1 && IsManifoldSolid &&
        _faces[0].SurfaceLabel is SphereFaceLabel sphere &&
        _faces[0].Surface.LiesOnAnalyticSupport(new SphereSurface3d(sphere.Frame, sphere.Radius));

    private bool TrySweepFreeTopology(Vector3d displacement, bool merge, out Brep? swept, CancellationToken cancellationToken)
    {
        swept = null;
        var pieces = new List<Brep>();
        var edges = new HashSet<BrepEdgeId>();
        var points = new HashSet<BrepVertexId>();
        foreach (var shell in _shells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!GetRegion(shell.Region).IsExterior)
                continue;
            foreach (var edge in shell.WireEdges)
            {
                if (!edges.Add(edge) || !GetRadialEdgeUses(edge).IsEmpty)
                    continue;
                if (!TryTranslateEdgeAsSheet(edge, displacement, out var wall, cancellationToken))
                    return false;
                pieces.Add(wall.Sheet);
            }
            if (shell.Vertex is not { } point || !points.Add(point))
                continue;
            if (!TryTranslateVertexAsSegment(point, displacement, out var rail))
                return false;
            var start = GetVertex(point);
            pieces.Add(new([start, start with { Point = rail.End }],
                [new(rail, new(0, 1), new(0), new(1)) { Tolerance = start.Tolerance }], [], [],
                [new(new(0), [], [new(0)])], [new(true, [new(0)])], Tolerance));
        }
        if (pieces.Count > 0)
        {
            swept = BrepStitcher.SewSweepOutline(pieces.ToArray(), Tolerance).MatchSewnTrimIntervals(0, cancellationToken);
            if (merge)
            {
                var shells = _shells.Where(shell => GetRegion(shell.Region).IsExterior)
                    .Select(shell => new BrepShell(new(0), [], shell.WireEdges.ToArray().Where(edges.Contains).ToArray(), shell.Vertex))
                    .Where(shell => !shell.WireEdges.IsEmpty || shell.Vertex.HasValue).ToArray();
                var exterior = new BrepRegion(true, Enumerable.Range(0, shells.Length).Select(i => new BrepShellId(i)).ToArray());
                var draft = new Brep(_vertices, _edges, _loops, _faces, shells, [exterior], tolerance: Tolerance);
                var lower = BrepStitcher.KeepFaces(draft, new bool[_faces.Length]);
                swept = MergePiecewise(lower, swept, mergeAsSheets: true, Tolerance, cancellationToken).Result;
            }
        }
        return true;
    }

    private bool TryPartitionSweepFaces(BrepEdgeId[] outline, Vector3d direction, CancellationToken cancellationToken,
        out bool[] back, out bool[] front)
    {
        var (natural, reversed) = ReadExteriorSweepSides();
        var barriers = outline.ToHashSet();
        var moving = new bool[_faces.Length];
        back = moving;
        front = new bool[_faces.Length];
        var queue = new Queue<BrepFaceId>();
        foreach (var edge in outline)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uses = GetRadialEdgeUses(edge);
            var first = uses[0];
            var side = new BrepFaceUse(first.Face, reversed[first.Face.Index] && !natural[first.Face.Index]);
            if (!TryGetEdgeUseBinormal(first, GetEdge(edge).Interval.Midpoint, side, out var frame, projectWhenTrimMissing: true))
                return false;
            var seed = frame.Binormal.Dot(direction) >= 0 ? first.Face : ReadRadialSector(first, side).Opposite?.Face;
            if (seed is not { } start)
                return false;
            Enqueue(start);
            while (queue.TryDequeue(out var face))
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var loop in GetFace(face).Loops)
                    foreach (var use in GetLoop(loop).Edges)
                        if (!barriers.Contains(use.Edge))
                            foreach (var neighbor in GetRadialEdgeUses(use.Edge))
                                Enqueue(neighbor.Face);
            }
        }
        for (var i = 0; i < _faces.Length; i++)
            front[i] = !moving[i] || HasLaminaEdge(new(i));
        return true;

        void Enqueue(BrepFaceId face)
        {
            if (moving[face.Index])
                return;
            moving[face.Index] = true;
            queue.Enqueue(face);
        }
    }

    private Brep CopySweepFaceGroup(bool[] keep)
    {
        var group = BrepStitcher.KeepFaces(this, keep, out _, out _, keepWires: false);
        var (natural, reversed) = group.ReadExteriorSweepSides();
        var sides = new BrepFaceUse[group._faces.Length];
        for (var i = 0; i < sides.Length; i++)
            sides[i] = new(new(i), reversed[i] && !natural[i]);
        var opposite = sides.Select(use => use with { IsReversed = !use.IsReversed });
        // The final stitch derives material regions from the swept boundary.
        return new(group._vertices, group._edges, group._loops, group._faces,
            [new(new(0), [.. sides, .. opposite])], [new(true, [new(0)])], Tolerance);
    }
}
