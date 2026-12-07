// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cap selection and shell difference in offset/offset_executive/p2.rs and crossing_loops.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep AssemblePrismCapOpenings(PrismGeometry geometry, Frame3d frame, Brep cavity, bool bottom, bool top, double tolerance,
        CancellationToken cancellationToken, SupportOffsetLineage? innerOrigins, ShellLineage? lineage)
    {
        var epsilon = Math.Min(tolerance / 8, geometry.Corridor / 4);
        var pair = BrepStitcher.Compose([this, cavity]);
        var faces = pair._faces.ToList();
        var loops = pair._loops.ToList();
        var take = new bool[pair._faces.Length];
        Array.Fill(take, true);
        var capSources = new List<int>();
        var added = new List<BrepFaceUse>();
        if (bottom)
            OpenCap(geometry.LowerFace, geometry.Lower, upper: false);
        if (top)
            OpenCap(geometry.UpperFace, geometry.Upper, upper: true);

        var outward = Enumerable.Range(0, _faces.Length).Where(i => take[i])
            .Select(i => ReadOutwardFaceUse(new(i))).ToList();
        for (var i = 0; i < cavity._faces.Length; i++)
        {
            var index = _faces.Length + i;
            if (take[index])
                outward.Add(new(new(index), !cavity.ReadOutwardFaceUse(new(i)).IsReversed));
        }
        outward.AddRange(added);
        var staged = new Brep(pair._vertices, pair._edges, [.. loops], [.. faces],
            [new(new(0), [.. outward])], [new(true, [new(0)])], tolerance);
        bool[] keep = [.. take, .. Enumerable.Repeat(true, added.Count)];
        var boundary = BrepStitcher.KeepFaces(staged, keep, out var edgeMap, out _, keepWires: false);
        var shell = BrepStitcher.AssembleSelectedBoundary(boundary, cancellationToken);
        if (!shell.IsManifoldSolid || shell.CheckTopology(cancellationToken).Length != 0)
            throw new InvalidOperationException("The retained cap rims do not close the prismatic shell.");
        lineage?.ReadRebuiltOpenings(this, cavity, innerOrigins!, take, capSources, edgeMap, shell._edges.Length);
        return shell;

        void OpenCap(BrepFaceId originalId, double level, bool upper)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var original = GetFace(originalId);
            var originalUse = ReadOutwardFaceUse(originalId);
            var reader = new PlanarProfileEdgeReader(frame, tolerance);
            var outerBoundary = ReadPrismCap(new(originalUse, level), reader, epsilon, cancellationToken);
            if (outerBoundary is null || ReadJoinPlane(original) is not { } plane)
                throw new NotSupportedException("The opening requires planar cap boundaries in the same chart.");

            var outerLoops = OrientOpeningLoops(outerBoundary, reverse: !upper, isCavity: false);
            var sourceLoops = new Dictionary<PlanarProfileLoop, BrepLoopId>(ReferenceEqualityComparer.Instance);
            for (var i = 0; i < outerLoops.Length; i++)
                sourceLoops.Add(outerLoops[i], original.Loops[i]);
            var bounds = original.Surface.ActiveSurfaceBounds;
            var cavityLoops = new List<PlanarProfileLoop>();
            for (var index = 0; index < cavity._faces.Length; index++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!cavity.IsPrismCapAtLevel(index, frame, level, epsilon))
                    continue;
                var innerUse = cavity.ReadOutwardFaceUse(new(index));
                if (cavity.ReadPrismCap(new(innerUse, level), reader, epsilon, cancellationToken) is not { } innerBoundary)
                    throw new NotSupportedException("An inset cap has no readable planar boundary at the opening.");
                var innerLoops = OrientOpeningLoops(innerBoundary, reverse: upper, isCavity: true);
                CheckPrismCapNesting(outerLoops, innerLoops, tolerance);
                cavityLoops.AddRange(innerLoops);
                var innerIndex = _faces.Length + index;
                var innerComposed = pair._faces[innerIndex];
                var reverseUv = innerUse.IsReversed == originalUse.IsReversed;
                for (var i = 0; i < innerLoops.Length; i++)
                {
                    var loop = pair.GetLoop(innerComposed.Loops[i]);
                    var trims = new BrepTrim[loop.TrimCount];
                    for (var j = 0; j < trims.Length; j++)
                    {
                        var trim = loop.GetTrim(reverseUv ? trims.Length - 1 - j : j);
                        var edge = trim.Edge!.Value;
                        var uv = pair.ProjectControlBoundary(pair.GetEdge(edge), plane, bounds, edge);
                        foreach (var point in uv.ControlPoints)
                            bounds = bounds.Include(new(point.X, point.Y));
                        trims[j] = trim with { ParameterCurve = uv, IsReversed = trim.IsReversed != reverseUv };
                    }
                    sourceLoops.Add(innerLoops[i], new(loops.Count));
                    loops.Add(new(trims));
                }
                take[innerIndex] = false;
            }
            if (cavityLoops.Count == 0)
                throw new NotSupportedException("The rebuilt prism has no cap at the opening level.");

            var regions = PlanarProfileRegion.GroupOrientedLoops([.. outerLoops, .. cavityLoops], requireDecidedContainment: true);
            foreach (var region in regions)
            {
                cancellationToken.ThrowIfCancellationRequested();
                BrepLoopId[] cap = [sourceLoops[region.Outer], .. region.Holes.Select(loop => sourceLoops[loop])];
                added.Add(new(new(faces.Count), originalUse.IsReversed));
                faces.Add(new BrepFace(plane, bounds, cap, originalUse.IsReversed, original.MassAttribute).WithTolerance(original.Tolerance));
                capSources.Add(originalId.Index);
            }
            take[originalId.Index] = false;
        }
    }

    private BrepFaceId FindHoledPrismCap(Frame3d frame, double level, double epsilon)
    {
        for (var i = 0; i < _faces.Length; i++)
        {
            if (IsPrismCapAtLevel(i, frame, level, epsilon))
                return new(i);
        }
        throw new NotSupportedException("The rebuilt prism has no cap at the opening level.");
    }

    private bool IsPrismCapAtLevel(int face, Frame3d frame, double level, double epsilon) =>
        TryGetPrismPlane(_faces[face], out var plane, out _) && plane.ZAxis.Cross(frame.ZAxis).Length <= 1e-12 &&
        GetPrismFaceHeights(_faces[face], frame) is { } heights &&
        Math.Max(Math.Abs(heights.Min - level), Math.Abs(heights.Max - level)) <= epsilon;

    private static PlanarProfileLoop[] OrientOpeningLoops(PrismCapBoundary boundary, bool reverse, bool isCavity)
    {
        var loops = new PlanarProfileLoop[boundary.Loops.Length];
        for (var i = 0; i < loops.Length; i++)
        {
            var loop = boundary.Loops[i];
            var positive = ((i == 0) != isCavity) != reverse;
            if ((loop.Area.Low > 0) != positive)
                throw new InvalidOperationException("The cap's original loop orientation is inconsistent.");
            loops[i] = reverse ? loop.Profile.Reverse() : loop.Profile;
        }
        return loops;
    }

    private static void CheckPrismCapNesting(PlanarProfileLoop[] stock, PlanarProfileLoop[] cavity, double tolerance)
    {
        foreach (var loop in cavity)
            if (loop.GetPlacement(stock[0], tolerance) is not PlanarLoopPlacement.Inside)
                throw new NotSupportedException("The inset boundary is not strictly inside the original cap outline.");
        foreach (var hole in stock.Skip(1))
        {
            var placement = hole.GetPlacement(cavity[0], tolerance);
            if (placement is PlanarLoopPlacement.Outside && cavity[0].GetPlacement(hole, tolerance) is PlanarLoopPlacement.Outside)
                continue;
            if (placement is not PlanarLoopPlacement.Inside ||
                !cavity.Skip(1).Any(inner => hole.GetPlacement(inner, tolerance) is PlanarLoopPlacement.Inside))
                throw new NotSupportedException("The inset cap enters an original through hole.");
        }
    }
}
