// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the shell and region construction in boolean/merge/p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep AssemblePiecewiseRegions(Brep first, Brep? second, double zone, CancellationToken cancellationToken)
    {
        var shells = GroupRadialFaceSides(cancellationToken);
        var owners = new BrepRegionId[shells.Length];
        var enclosingShells = new List<int> { -1 };
        var material = new List<bool> { false };
        for (var i = 0; i < shells.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (GetShellVolumeSign(shells[i]) >= 0)
                continue;
            owners[i] = new(material.Count);
            enclosingShells.Add(i);
            material.Add(false);
        }
        var separated = BuildSnapshot();
        if (material.Count == 1)
            return separated;
        var containment = new ShellContainmentSearch(separated, cancellationToken);
        for (var i = 0; i < shells.Length; i++)
        {
            if (owners[i].Index > 0)
                continue;
            if (!containment.TryFindContainer(new(i), out var parent))
                throw new InvalidOperationException("A merged shell has no resolved containing region.");
            if (parent is { } enclosing)
                owners[i] = owners[enclosing.Index];
        }

        var classified = BuildSnapshot();
        for (var i = 1; i < material.Count; i++)
            material[i] = ReadPiecewiseMaterial(classified, new(i), first, second, zone, cancellationToken);
        return BuildSnapshot();

        Brep BuildSnapshot()
        {
            var ownerShells = Enumerable.Range(0, material.Count).Select(_ => new List<BrepShellId>()).ToArray();
            var topology = new BrepShell[shells.Length];
            for (var i = 0; i < topology.Length; i++)
            {
                topology[i] = new(owners[i], shells[i]);
                var region = owners[i].Index;
                if (enclosingShells[region] == i)
                    ownerShells[region].Insert(0, new(i));
                else
                    ownerShells[region].Add(new(i));
            }
            var regions = ownerShells.Select((items, i) => new BrepRegion(i == 0, items.ToArray(), !material[i])).ToArray();
            return new(_vertices, _edges, _loops, _faces, topology, regions, _authoredRadialUses, tolerance: zone);
        }
    }

    internal BrepFaceUse[][] GroupRadialFaceSides(CancellationToken cancellationToken)
    {
        var parents = Enumerable.Range(0, 2 * _faces.Length).ToArray();
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var radial = GetRadialEdgeUses(new(i));
            for (var j = 0; j < radial.Length; j++)
            {
                var current = radial[j];
                var next = radial[(j + 1) % radial.Length];
                parents[Root(SideIndex(current.Face, current.IsUpper))] = Root(SideIndex(next.Face, !next.IsUpper));
            }
        }
        return Enumerable.Range(0, parents.Length).GroupBy(Root)
            .Select(group => group.Select(side => new BrepFaceUse(new(side / 2), side % 2 != 0)).ToArray()).ToArray();

        static int SideIndex(BrepFaceId face, bool upper) => 2 * face.Index + (upper ? 1 : 0);

        int Root(int side)
        {
            while (parents[side] != side)
            {
                parents[side] = parents[parents[side]];
                side = parents[side];
            }
            return side;
        }
    }

    private static bool ReadPiecewiseMaterial(Brep partition, BrepRegionId region, Brep first, Brep? second, double zone,
        CancellationToken cancellationToken)
    {
        var probeZone = zone / 8;
        foreach (var shell in partition.GetRegion(region).Shells)
        foreach (var side in partition.GetShell(shell).Faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!partition.TryGetFaceInteriorPoint(side.Face, out var sample) ||
                !partition.GetFace(side.Face).Surface.TryEvaluateNormal(sample.SurfaceParameters.X, sample.SurfaceParameters.Y, out var normal))
                continue;
            var direction = side.IsReversed ? normal.Scale(-1) : normal;
            for (var step = 8d; step >= .5; step /= 2)
            {
                var point = sample.Point.Along(direction, step * zone);
                if (point == sample.Point || !point.IsFinite ||
                    partition.ClassifyPoint(point, tolerance: probeZone, bodyTolerance: probeZone).Region != region)
                    continue;
                var a = ReadOwner(first, point);
                var b = second is null ? false : ReadOwner(second, point);
                if (a == true || b == true)
                    return true;
                if (a == false && b == false)
                    return false;
            }
        }
        throw new InvalidOperationException("A bounded merged region has no resolved material classification.");

        bool? ReadOwner(Brep operand, Point3d point) =>
            operand.ClassifyPoint(point, tolerance: probeZone, bodyTolerance: probeZone).Region is { } owner
                ? !operand.GetRegion(owner).IsVoid : null;
    }
}
