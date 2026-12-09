// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the open swept-bar shell of SolidCore's offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellSweptRectangularOpening(BrepFaceId opening, double wall, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage = null)
    {
        if (TryReadSweptRectangularOpening(opening, wall, tolerance, cancellationToken) is not { } stock)
            return null;
        try
        {
            return BuildShell();
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        Brep? BuildShell()
        {
            cancellationToken.ThrowIfCancellationRequested();
            var radius = stock.Radius;
            var halfWidth = stock.HalfWidth - wall;
            var halfDepth = stock.HalfDepth - wall;
            var endLevel = (stock.Radius + stock.Exit) - wall;
            var finalHeight = stock.Entry + radius;
            if (!Frame3d.TryCreate(new(radius, 0, -stock.Entry), new(-1, 0, 0), new(0, 0, -1), out var turn) ||
                !Frame3d.TryReadOrthonormalAxes(stock.Frame.Origin, stock.Frame.XAxis, stock.Frame.YAxis.Scale(-1), out var placement))
                return null;

            Point3d a = new(0, -halfDepth, -halfWidth), b = new(0, halfDepth, -halfWidth);
            Point3d c = new(0, halfDepth, halfWidth), d = new(0, -halfDepth, halfWidth);
            ICurve3d[] section = [new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, d), new LineSegment3d(d, a)];
            Point3d start = new(0, 0, -stock.Entry), end = new(radius, 0, -finalHeight);
            ICurve3d[] spine =
            [
                new LineSegment3d(default, start),
                new CircularArc3d(new(turn, radius), 0, Math.PI / 2),
                new LineSegment3d(end, new(endLevel, 0, -finalHeight)),
            ];

            // Build in the local bend frame so both tangent stations share the same analytic sweep.
            // The independently certified source clearance leaves room for the subsequent rigid placement.
            var local = BrepPrimitives.CreatePlanarPathSweep(section, spine, tolerance: tolerance);
            var cavity = local.Transform(Transform3d.FromFrame(placement), preserveTolerances: true);
            var budget = ((RoundedInterval)stock.BoundaryFit).TightMultiply(.125).Low;
            if ((cavity._faces.Length, cavity._edges.Length, cavity._vertices.Length) != (14, 28, 16) ||
                cavity.GetMaterialCensus() != (1, 0) || !cavity.IsManifoldSolid ||
                ReadGeneratedCap(cavity, near: true) is not { } portal || ReadGeneratedCap(cavity, near: false) is not { } outlet ||
                !cavity.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;

            ShellLineage? assembly = null;
            if (lineage is not null)
            {
                if (ReadSweptRectangularCavityOrigins(cavity, stock, opening, portal, outlet, halfWidth, halfDepth,
                        budget, cancellationToken) is not { } origins)
                    return null;
                assembly = new ShellLineage(outerOffset: false);
                assembly.ReadOpenBranchCells(this, origins);
            }
            if (BrepStitcher.ImprintPlanarInterface(this, opening, cavity, portal, cancellationToken,
                    trackOrigins: assembly is not null) is not { } imprints)
                return null;

            // The imprint removes the inner rectangle of the original planar cap. It does
            // not relocate any part of the exterior or its original four entrance edges.
            var result = AssemblePlanarInterface(imprints.First.Imprint, imprints.First.Removed, imprints.Second.Imprint,
                imprints.Second.Removed, subtract: true, keepPlanarSeams: true, tolerance, cancellationToken, assembly);
            if (result is null || (result._faces.Length, result._edges.Length, result._vertices.Length) != (27, 56, 32) ||
                result.GetMaterialCensus() != (1, 0) || !result.IsManifoldSolid ||
                !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;
            foreach (var retained in _edges)
                if (result._edges.Count(edge => ReferenceEquals(retained.Curve, edge.Curve) && retained.Interval == edge.Interval) != 1)
                    return null;
            if (assembly is not null)
            {
                if (assembly.Faces is not { } faceOrigins || faceOrigins.Length != result._faces.Length ||
                    assembly.Edges is not { } edgeOrigins || edgeOrigins.Length != result._edges.Length ||
                    faceOrigins.Any(origins => origins.Length != 1) || edgeOrigins.Any(origins => origins.Length != 1))
                    return null;
                lineage!.ReadBoundary(assembly);
            }
            return result;

            BrepFaceId? ReadGeneratedCap(Brep body, bool near)
            {
                BrepFaceId? match = null;
                for (var i = 0; i < body._faces.Length; i++)
                {
                    var id = new BrepFaceId(i);
                    var face = body.GetFace(id);
                    if (face.Loops.Length != 1 || body.GetLoop(face.Loops[0]).TrimCount != 4)
                        continue;
                    var allOnStation = true;
                    foreach (var point in face.Surface.ControlPoints)
                    {
                        var coordinates = SweepOpeningLocal(stock.Frame, point);
                        var planeGap = near ? coordinates.Z : coordinates.X.TightSubtract(endLevel);
                        allOnStation &= planeGap.Magnitude <= budget;
                    }
                    if (!allOnStation)
                        continue;
                    if (match.HasValue || body.ReadRing(body.GetFaceEdgeIds(id)) is not { } rim)
                        return null;
                    var quadrants = 0;
                    foreach (var point in rim.Corners)
                    {
                        var coordinates = SweepOpeningLocal(stock.Frame, point);
                        var horizontal = near ? coordinates.X : coordinates.Z.TightSubtract(finalHeight);
                        var xPositive = horizontal.Low > 0;
                        var yPositive = coordinates.Y.Low > 0;
                        if (!(horizontal.TightSubtract(xPositive ? halfWidth : -halfWidth).Magnitude <= budget &&
                            coordinates.Y.TightSubtract(yPositive ? halfDepth : -halfDepth).Magnitude <= budget))
                            return null;
                        quadrants |= 1 << ((xPositive ? 1 : 0) | (yPositive ? 2 : 0));
                    }
                    if (quadrants != 15)
                        return null;
                    match = id;
                }
                return match;
            }
        }
    }

    private SupportOffsetLineage? ReadSweptRectangularCavityOrigins(Brep cavity, SweptRectangularOpeningStock stock,
        BrepFaceId opening, BrepFaceId portal, BrepFaceId outlet, double halfWidth, double halfDepth, double budget,
        CancellationToken cancellationToken)
    {
        var portalEdges = cavity.GetFaceEdgeIds(portal);
        if (portalEdges.Length != 4)
            return null;
        var generated = new BrepFaceId[12];
        var usedRoles = 0;
        foreach (var id in portalEdges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = cavity.GetEdge(id);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                OtherFace(cavity, id, portal) is not { } mate)
                return null;
            var a = SweepOpeningLocal(stock.Frame, cavity.GetVertex(start).Point);
            var b = SweepOpeningLocal(stock.Frame, cavity.GetVertex(end).Point);
            var role = On(a.Y, b.Y, halfDepth) ? 1 : On(a.Y, b.Y, -halfDepth) ? 2 :
                On(a.X, b.X, halfWidth) ? 4 : On(a.X, b.X, -halfWidth) ? 8 : 0;
            if (role == 0 || (usedRoles & role) != 0)
                return null;
            usedRoles |= role;
            generated[SweptRectangleRoleIndex(role)] = mate;
        }

        var seen = generated.AsSpan(0, 4).ToArray().ToHashSet();
        seen.Add(portal);
        if (seen.Count != 5 || seen.Contains(outlet))
            return null;
        // Each full ring links one front face to one bend face and one bend face to one
        // final face. Resolve correspondence through the actual shared cavity edges.
        for (var band = 1; band <= 2; band++)
        {
            for (var role = 0; role < 4; role++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var source = generated[(band - 1) * 4 + role];
                var neighbors = new List<BrepFaceId>(1);
                foreach (var id in cavity.GetFaceEdgeIds(source))
                {
                    if (OtherFace(cavity, id, source) is not { } neighbor)
                        return null;
                    if (!seen.Contains(neighbor))
                        neighbors.Add(neighbor);
                }
                if (neighbors is not [var next] || next == outlet)
                    return null;
                generated[band * 4 + role] = next;
            }
            for (var role = 0; role < 4; role++)
                if (!seen.Add(generated[band * 4 + role]))
                    return null;
        }
        if (!seen.Add(outlet) || seen.Count != cavity._faces.Length ||
            !cavity.GetFaceEdgeIds(outlet).Select(id => OtherFace(cavity, id, outlet)).ToHashSet()
                .SetEquals(generated.Skip(8).Select(face => (BrepFaceId?)face)))
            return null;

        var faces = new int[cavity._faces.Length][];
        faces[portal.Index] = [opening.Index];
        faces[outlet.Index] = [stock.End.Index];
        for (var i = 0; i < generated.Length; i++)
            faces[generated[i].Index] = [stock.FaceByBandRole[i].Index];

        // This source has one edge for each adjacent pair of faces. A new edge with
        // ambiguous or absent paired backing has no certified source in this route.
        var operands = new Dictionary<(int, int), int>();
        for (var i = 0; i < _edges.Length; i++)
        {
            var uses = GetRadialEdgeUses(new(i));
            if (uses is not [var first, var second] || first.Face == second.Face ||
                !operands.TryAdd(Pair(first.Face.Index, second.Face.Index), i))
                return null;
        }
        var edges = new int[cavity._edges.Length][];
        var assigned = new HashSet<int>();
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uses = cavity.GetRadialEdgeUses(new(i));
            if (uses is not [var first, var second] ||
                !operands.TryGetValue(Pair(faces[first.Face.Index][0], faces[second.Face.Index][0]), out var original) ||
                !assigned.Add(original))
                return null;
            edges[i] = [original];
        }
        return assigned.Count == _edges.Length ? new(faces, edges) : null;

        bool On(RoundedInterval a, RoundedInterval b, double level) =>
            a.TightSubtract(level).Magnitude <= budget && b.TightSubtract(level).Magnitude <= budget;

        static (int, int) Pair(int a, int b) => a < b ? (a, b) : (b, a);

        static BrepFaceId? OtherFace(Brep body, BrepEdgeId id, BrepFaceId owner) => body.GetRadialEdgeUses(id) switch
        {
            [var a, var b] when a.Face == owner && b.Face != owner => b.Face,
            [var a, var b] when b.Face == owner && a.Face != owner => a.Face,
            _ => null,
        };
    }
}
