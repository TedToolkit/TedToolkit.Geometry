// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Applies the cylindrical cutters from SolidCore's dogbone tests to exact prismatic voids.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryCutPrismaticDogbonePocket(ReadOnlySpan<DogboneTool> tools, CancellationToken cancellationToken)
    {
        if (tools.IsEmpty || !IsManifoldSolid)
            return null;
        var tolerance = Math.Clamp(Tolerance / 16, 1e-9, 1e-7);
        var outward = LazyInitializer.EnsureInitialized(ref _outwardFaceSides, ReadOutwardSides);
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var top = new BrepFaceId(i);
            if (GetFace(top).Loops.Length != 2 || ReadDogboneOutward(top, outward) is not { } normal ||
                Math.Abs(normal.Dot(tools[0].Cylinder.Axis)) < 1 - 1e-12 ||
                !TryReadPlatePlane(i, out var plane) || !Frame3d.TryCreateFromStep(plane.Origin, normal, default, out var frame))
                continue;

            if (TryReadDogbonePocket(top, frame, outward, tolerance, cancellationToken) is not { } pocket)
                continue;
            var disks = new PlanarProfileRegion[tools.Length];
            var count = 0;
            foreach (var tool in tools)
            {
                var c = tool.Cylinder;
                var a = frame.ToLocal(c.Base);
                var b = frame.ToLocal(c.Base.Along(c.Axis, c.Height));
                var low = Math.Min(a.Z, b.Z);
                var high = Math.Max(a.Z, b.Z);
                if (!pocket.VerticalEdges.Contains(tool.Edge) || double.Hypot(a.X - b.X, a.Y - b.Y) > tolerance ||
                    high < -tolerance || low > pocket.Floor + tolerance ||
                    pocket.Blind && low < pocket.Floor - tolerance)
                    break;
                disks[count++] = new(new PlanarProfileLoop([new ProfileArc(new(a.X, a.Y), c.Radius, 0, Math.Tau)]), []);
            }
            if (count == tools.Length && TryReplaceDogbonePocket(pocket, frame, disks, tolerance, cancellationToken) is { } closed)
                return closed;
        }
        return null;
    }

    private sealed record DogbonePocket(BrepFaceId Top, BrepFaceId Bottom, BrepFaceId[] Walls,
        HashSet<BrepEdgeId> VerticalEdges, double Floor, bool Blind);

    private DogbonePocket? TryReadDogbonePocket(BrepFaceId top, Frame3d frame, bool?[] outward,
        double tolerance, CancellationToken cancellationToken)
    {
        var rim = GetLoop(GetFace(top).Loops[1]).Edges;
        if (rim.Length < 3)
            return null;
        var walls = new BrepFaceId[rim.Length];
        var lowerEdges = new HashSet<BrepEdgeId>();
        var verticalEdges = new HashSet<BrepEdgeId>();
        BrepFaceId? bottom = null;
        double? floor = null;
        for (var i = 0; i < rim.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var topEdge = rim[i].Edge;
            if (!TryReadDogboneLine(topEdge, out var topLine) || OtherFace(topEdge, top) is not { } wall ||
                ReadDogboneOutward(wall, outward) is not { } wallNormal || Math.Abs(wallNormal.Dot(frame.ZAxis)) > 1e-12 ||
                GetFace(wall).Loops.Length != 1)
                return null;

            var loop = GetLoop(GetFace(wall).Loops[0]).Edges;
            if (loop.Length != 4)
                return null;
            walls[i] = wall;
            var topFrom = frame.ToLocal(topLine.Start);
            var topTo = frame.ToLocal(topLine.End);
            if (Math.Max(Math.Abs(topFrom.Z), Math.Abs(topTo.Z)) > tolerance)
                return null;
            BrepEdgeId? lowerEdge = null;
            var wallVerticals = 0;
            foreach (var use in loop)
            {
                if (use.Edge == topEdge)
                    continue;
                if (!TryReadDogboneLine(use.Edge, out var line))
                    return null;
                var a = frame.ToLocal(line.Start);
                var b = frame.ToLocal(line.End);
                if (Math.Abs(a.Z) <= tolerance || Math.Abs(b.Z) <= tolerance)
                {
                    if (Math.Min(a.Z, b.Z) >= -tolerance || double.Hypot(a.X - b.X, a.Y - b.Y) > tolerance)
                        return null;
                    floor ??= Math.Min(a.Z, b.Z);
                    if (Math.Abs(Math.Min(a.Z, b.Z) - floor.Value) > tolerance)
                        return null;
                    wallVerticals++;
                    verticalEdges.Add(use.Edge);
                }
                else
                {
                    if (!(a.Z < 0 && b.Z < 0 && Math.Abs(a.Z - b.Z) <= tolerance) || lowerEdge.HasValue)
                        return null;
                    floor ??= a.Z;
                    if (Math.Abs(a.Z - floor.Value) > tolerance)
                        return null;
                    lowerEdge = use.Edge;
                }
            }

            if (lowerEdge is not { } low || wallVerticals != 2 || !lowerEdges.Add(low) ||
                OtherFace(low, wall) is not { } candidate || bottom.HasValue && candidate != bottom.Value)
                return null;
            bottom = candidate;
        }

        if (bottom is not { } end || floor is not { } depth || walls.Distinct().Count() != walls.Length ||
            ReadDogboneOutward(end, outward) is not { } endNormal || Math.Abs(endNormal.Dot(frame.ZAxis)) < 1 - 1e-12)
            return null;
        var blind = endNormal.Dot(frame.ZAxis) > 0;
        var bottomFace = GetFace(end);
        if (bottomFace.Loops.Length != (blind ? 1 : 2))
            return null;
        var bottomLoop = GetLoop(bottomFace.Loops[blind ? 0 : 1]).Edges;
        if (bottomLoop.Length != lowerEdges.Count || bottomLoop.ToArray().Any(use => !lowerEdges.Contains(use.Edge)))
            return null;
        return new(top, end, walls, verticalEdges, depth, blind);

        BrepFaceId? OtherFace(BrepEdgeId id, BrepFaceId expected)
        {
            var uses = GetRadialEdgeUses(id);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face)
                return null;
            return uses[0].Face == expected ? uses[1].Face : uses[1].Face == expected ? uses[0].Face : null;
        }
    }

    private Brep? TryReplaceDogbonePocket(DogbonePocket pocket, Frame3d frame, PlanarProfileRegion[] disks,
        double tolerance, CancellationToken cancellationToken)
    {
        try
        {
            var topProfiles = ReadPlanarSheetProfiles(frame, tolerance, new HashSet<int> { pocket.Top.Index }, cancellationToken).Regions;
            if (topProfiles.Length != 1 || topProfiles[0].Holes.Length != 1)
                return null;
            var top = topProfiles[0];
            var originalVoid = new PlanarProfileRegion(top.Holes[0].Reverse(), []);
            // A profile union removes the re-entrant vertex in one operation before any trim is rebuilt.
            var expanded = PlanarProfileBoolean.Combine([originalVoid], disks, PlanarBooleanOperation.Union,
                tolerance, cancellationToken);
            if (expanded.Length != 1 || !expanded[0].Holes.IsEmpty ||
                expanded[0].Outer.GetPlacement(top.Outer, tolerance) != PlanarLoopPlacement.Inside)
                return null;

            var hole = expanded[0].Outer.Reverse();
            var walls = MakePrism(expanded[0]);
            var topCap = MakePrism(new(top.Outer, [hole]));
            var parts = new List<Brep>
            {
                RemoveFaces([pocket.Top, pocket.Bottom, .. pocket.Walls], cancellationToken),
                TakeCaps(topCap, upper: true),
                walls.RemoveFaces(ReadCaps(walls, removeTop: true, removeBottom: !pocket.Blind), cancellationToken),
            };

            if (!pocket.Blind)
            {
                var bottom = ReadPlanarSheetProfiles(frame, tolerance, new HashSet<int> { pocket.Bottom.Index }, cancellationToken).Regions;
                if (bottom.Length != 1 || bottom[0].Holes.Length != 1 ||
                    expanded[0].Outer.GetPlacement(bottom[0].Outer, tolerance) != PlanarLoopPlacement.Inside)
                    return null;
                parts.Add(TakeCaps(MakePrism(new(bottom[0].Outer, [hole])), upper: false));
            }

            var stitched = BrepStitcher.ClosePreparedOpenings(parts.ToArray(), Math.Max(Tolerance, DefaultTolerance), preserveSourceData: true);
            return stitched.ProducesSolid && stitched.Body.GetMaterialCensus().SolidCount == GetMaterialCensus().SolidCount
                ? stitched.Body : null;
        }
        catch (Exception error) when (IsPrismRefusal(error))
        {
            return null;
        }

        Brep MakePrism(PlanarProfileRegion region) =>
            BrepPrimitives.CreateProfilePrism(region, frame, pocket.Floor, 0, tolerance, Math.Max(Tolerance, DefaultTolerance));

        Brep TakeCaps(Brep prism, bool upper)
        {
            var keep = ReadCaps(prism, removeTop: upper, removeBottom: !upper).Single();
            return prism.RemoveFaces(Enumerable.Range(0, prism.Faces.Length).Where(i => i != keep.Index)
                .Select(i => new BrepFaceId(i)).ToArray(), cancellationToken);
        }

        BrepFaceId[] ReadCaps(Brep prism, bool removeTop, bool removeBottom)
        {
            var sides = prism.ReadOutwardSides();
            var found = new List<BrepFaceId>();
            for (var i = 0; i < prism.Faces.Length; i++)
            {
                if (prism.ReadDogboneOutward(new(i), sides) is not { } normal)
                    continue;
                var sign = normal.Dot(frame.ZAxis);
                if (removeTop && sign >= 1 - 1e-12 || removeBottom && sign <= -1 + 1e-12)
                    found.Add(new(i));
            }
            return found.ToArray();
        }
    }
}
