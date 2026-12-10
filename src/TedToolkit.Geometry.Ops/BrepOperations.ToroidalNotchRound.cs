// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two cap rim selections in SolidCore's notched half-torus round.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundToroidalNotchSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds.Length < 3 || body.Faces.Length != 3 ||
            !body.Faces.Any(face => face.SurfaceLabel is TorusSurfaceRecord) ||
            !body.Faces.Any(face => face.SurfaceLabel is CylinderSurfaceRecord))
            return null;
        var stock = BrepConverter.ToKernel(body, validateTopology: true);
        var ids = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        var caps = ids.Where(id => stock.GetFace(id) is { Plane: not null, Loops.Length: 2 }).ToArray();
        var toroidal = ids.Where(id => stock.GetFace(id).SurfaceLabel is TorusFaceLabel).ToArray();
        var cylindrical = ids.Where(id => stock.GetFace(id).SurfaceLabel is CylinderFaceLabel).ToArray();
        if (caps is not [var cap] || toroidal is not [var torus] || cylindrical is not [var notch] ||
            stock.GetFace(torus).SurfaceLabel is not TorusFaceLabel ring)
            return null;

        var capLoops = stock.GetFace(cap).Loops.ToArray().Select(id => stock.GetLoop(id).Edges.ToArray()).ToArray();
        var outerLoops = capLoops.Where(loop => loop.Any(use => Pairs(use.Edge, notch))).ToArray();
        var innerLoops = capLoops.Where(loop => loop.All(use => Pairs(use.Edge, torus))).ToArray();
        if (outerLoops is not [var outerLoop] || innerLoops is not [var innerLoop] || innerLoop.Length == 0 ||
            !outerLoop.All(use => Pairs(use.Edge, torus) || Pairs(use.Edge, notch)))
            return null;
        var outerRims = outerLoop.Where(use => Pairs(use.Edge, torus)).ToArray();
        var required = outerLoop.Concat(innerLoop).Select(use => use.Edge).ToHashSet();
        if (outerRims.Length == 0 || required.Count != outerLoop.Length + innerLoop.Length || rounds.Length != required.Count)
            return null;

        var radius = rounds[0].Radius;
        var picked = new HashSet<BrepEdgeId>();
        foreach (var pick in rounds)
            if (pick.Radius != radius || !required.Contains(pick.Edge) || !picked.Add(pick.Edge))
                return null;

        var notchRims = outerLoop.Where(use => Pairs(use.Edge, notch)).Select(use => use.Edge).ToArray();
        stock = stock.RestrictToroidalNotchCapCurves(notchRims, token);
        var boundaries = new List<IReadOnlyList<SurfaceBoundaryEdge>>(outerRims.Length);
        foreach (var use in outerRims)
        {
            token.ThrowIfCancellationRequested();
            var edge = stock.GetEdge(use.Edge);
            boundaries.Add([new(edge.Curve, edge.Interval), new(edge.Curve, edge.Interval, IsReversed: true)]);
        }
        var placement = SurfaceSeams.PlaceInWidestGap(new TorusSurface3d(ring.Frame, ring.MajorRadius,
            ring.MinorRadius, ring.TubeStartRadians), boundaries, stock.Tolerance);
        var candidate = stock;
        if (placement is { Sweep.Gap: { Length: > 0 }, Surface: TorusSurface3d shifted } &&
            stock.TryMoveToroidalBandSeam(torus, shifted.Frame.XAxis, out var moved, token))
        {
            if (stock.Faces.Length != moved.Faces.Length ||
                !ReferenceEquals(stock.GetFace(cap).NurbsForm, moved.GetFace(cap).NurbsForm) ||
                !ReferenceEquals(stock.GetFace(notch).NurbsForm, moved.GetFace(notch).NurbsForm))
                return null;
            candidate = moved;
        }
        if (!candidate.TryAssembleToroidalNotchRound(cap, torus, notch, radius, 1e-8, out var rounded, token) ||
            rounded.Faces.Length != stock.Faces.Length + 3)
            return null;

        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        token.ThrowIfCancellationRequested();
        return (record, Enumerable.Range(stock.Faces.Length, 3).Select(i => new BrepFaceId(i)).ToImmutableArray());

        bool Pairs(BrepEdgeId id, BrepFaceId wall) => stock.GetRadialEdgeUses(id) is [var a, var b] &&
            ((a.Face, b.Face) == (cap, wall) || (a.Face, b.Face) == (wall, cap));
    }
}
