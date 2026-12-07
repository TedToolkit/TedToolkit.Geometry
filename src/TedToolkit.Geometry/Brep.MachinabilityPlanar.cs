// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar corner and wall checks in SolidCore's eval/machinability.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private ImmutableArray<MachinabilityCorner> ReadMachiningCorners(MachiningFace?[] faces, bool?[] outward,
        Vector3d[] setups, CancellationToken cancellationToken)
    {
        var result = ImmutableArray.CreateBuilder<MachinabilityCorner>();
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = new BrepEdgeId(i);
            if (!TryReadDogboneLine(edge, out var line) ||
                !line.End.OffsetFrom(line.Start).TryGetLengthAndDirection(out var length, out var axis) ||
                AlongMachiningSetup(axis, setups) is not { } setup)
                continue;

            var uses = GetRadialEdgeUses(edge);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face)
                continue;
            var a = uses[0];
            var b = uses[1];
            if (faces[a.Face.Index] is not { Plane: { } planeA } first ||
                faces[b.Face.Index] is not { Plane: { } planeB } second)
                continue;

            var reversedA = GetLoop(GetFace(a.Face).Loops[a.LoopIndex]).GetTrim(a.TrimIndex).IsReversed;
            var reversedB = GetLoop(GetFace(b.Face).Loops[b.LoopIndex]).GetTrim(b.TrimIndex).IsReversed;
            var intoA = reversedA == outward[a.Face.Index] ? planeA.Cross(axis) : axis.Cross(planeA);
            var intoB = reversedB == outward[b.Face.Index] ? planeB.Cross(axis) : axis.Cross(planeB);
            if (intoA.TryNormalizeDirection(out var unitA) && intoB.TryNormalizeDirection(out var unitB) &&
                unitA.Dot(planeB) > 1e-3 && unitB.Dot(planeA) > 1e-3 &&
                !MachiningSetupClears(axis, setups, first.Reach, second.Reach))
                result.Add(new(edge, a.Face, b.Face, setup, length, line.Start.Midpoint(line.End)));
        }
        return result.ToImmutable();
    }

    private (ImmutableArray<MachinabilityThinWall> Walls, bool Checked) ReadMachiningThinWalls(MachiningFace?[] faces,
        double minimumWall, CancellationToken cancellationToken)
    {
        const int gridSize = 5;
        const int maximumChecks = 400_000;
        var planes = new List<(BrepFaceId Id, Vector3d Normal, Point3d[] Boundary)>();
        for (var i = 0; i < faces.Length; i++)
            if (faces[i] is { Plane: { } normal } face)
                planes.Add((new(i), normal, face.Boundary));
        if ((long)planes.Count * (planes.Count - 1) / 2 > 100_000_000)
            return ([], false);

        var result = ImmutableArray.CreateBuilder<MachinabilityThinWall>();
        var checks = 0;
        for (var i = 0; i < planes.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = planes[i];
            var normal = a.Normal;
            var reference = Math.Abs(normal.X) < .9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
            if (!normal.Cross(reference).TryNormalizeDirection(out var u) || !normal.Cross(u).TryNormalizeDirection(out var v))
                continue;
            var aU = MachiningExtent(a.Boundary, u);
            var aV = MachiningExtent(a.Boundary, v);
            var origin = a.Boundary[0];
            for (var j = i + 1; j < planes.Count; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var b = planes[j];
                if (normal.Dot(b.Normal) > -MachiningParallel)
                    continue;
                var thickness = origin.GetSignedProjection(b.Boundary[0], normal);
                if (!(thickness > MachiningLevel && thickness < minimumWall))
                    continue;

                var bU = MachiningExtent(b.Boundary, u);
                var bV = MachiningExtent(b.Boundary, v);
                var uMin = Math.Max(aU.Min, bU.Min);
                var uMax = Math.Min(aU.Max, bU.Max);
                var vMin = Math.Max(aV.Min, bV.Min);
                var vMax = Math.Min(aV.Max, bV.Max);
                if (!(uMax - uMin > MachiningLevel && vMax - vMin > MachiningLevel))
                    continue;

                var baseU = origin.GetSignedProjection(default, u);
                var baseV = origin.GetSignedProjection(default, v);
                Point3d? witness = null;
                for (var row = 0; row < gridSize && !witness.HasValue; row++)
                    for (var column = 0; column < gridSize; column++)
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        if (++checks > maximumChecks)
                            return ([], false);
                        var x = double.Lerp(uMin, uMax, (row + .5) / gridSize);
                        var y = double.Lerp(vMin, vMax, (column + .5) / gridSize);
                        var onA = origin.Along(u, x - baseU).Along(v, y - baseV);
                        var onB = onA.Along(normal, -thickness);
                        if (ClosestPointOnFace(a.Id, onA, MachiningLevel) is { Distance: <= MachiningLevel } &&
                            ClosestPointOnFace(b.Id, onB, MachiningLevel) is { Distance: <= MachiningLevel })
                        {
                            witness = onA.Along(normal, -thickness * .5);
                            break;
                        }
                    }

                if (witness.HasValue)
                    result.Add(new(a.Id, b.Id, thickness, witness.Value));
            }
        }
        return (result.ToImmutable(), true);
    }
}
