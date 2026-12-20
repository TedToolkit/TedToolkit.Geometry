// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sheet shell and ruled boundary walls in SolidCore's offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Thickens a supported sheet into a solid.</summary>
    /// <param name="thickness">The signed distance, with magnitude at most 1e6. A single face uses its natural
    /// normal. A supported multi-face sheet uses the normals of its first oriented sheet sides.</param>
    /// <param name="symmetric">Whether the two caps lie half the distance on either side of the sheet.</param>
    /// <param name="tolerance">The positive model-space tolerance, or the sheet's tolerance when positive.</param>
    /// <param name="cancellationToken">Cancels certification and topology construction.</param>
    /// <returns>A closed manifold solid in a new snapshot.</returns>
    /// <remarks>Single-face sheets use paired caps and ruled boundary walls. The cap offsets must retain the sheet's
    /// boundary correspondence, and each boundary edge requires a finite spline representation in its intrinsic parameter.
    /// Coplanar walls can merge across their shared connector. A sheet made of two perpendicular rectangles sharing one
    /// complete side supports one-sided thickening into its corner when the two inset walls fit within both rectangles.
    /// The operation also accepts two rectangular legs tangent to a complete extruded quarter-cylinder.
    /// An outward one-sided offset of two spherical patches sharing a meridian retains the seam on both skins.
    /// A symmetric bend requires both offset radii to remain positive within the geometry tolerance.
    /// A one-sided thickening of a coaxial cup can retain a regular offset outer quarter-torus bend. An inward
    /// thickening can bridge a collapsed bend where the displaced floor and wall meet.
    /// A coaxial cup also supports symmetric thickening when both offset bends remain regular ring tori.
    /// This route rebuilds both skins from unannotated spline geometry with default face, edge and vertex zones.
    /// The rebuilt solid preserves the geometric skin correspondence and assigns new topology, parameter charts and tolerances.
    /// This bend route requires geometry without attached labels, definitions or mass attributes.
    /// A four-patch ruled loft from a tangent rim to a rectangle can thicken outward where the adjacent
    /// offsets meet in four creases and leave one straight bridge at each rectangular corner.</remarks>
    /// <exception cref="ArgumentException">The input is a solid or has unsupported sheet topology for the requested thickening.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The thickness or tolerance is invalid.</exception>
    /// <exception cref="BrepOffsetRadiusCollapseException">A supported spherical cap or cylindrical bend collapses in
    /// a one-sided offset, or the inward second stage of a symmetric bend collapses the first offset's radius.</exception>
    /// <exception cref="InvalidOperationException">An offset folds or the walls cannot enclose a solid.</exception>
    /// <exception cref="NotSupportedException">The offset changes the boundary topology or a wall cannot be modeled.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep ThickenSheet(double thickness, bool symmetric = false, double? tolerance = null,
        CancellationToken cancellationToken = default) =>
        ThickenSheetCore(thickness, symmetric, tolerance, cancellationToken, trackLineage: false, out _);

    internal (Brep Body, int[][] Faces, int[][] Edges) ThickenSheetWithLineage(double thickness, bool symmetric,
        double? tolerance, CancellationToken cancellationToken)
    {
        if (_faces.Length == 3 && !IsManifoldSolid &&
            TryThickenCylindricalBendSheet(thickness, symmetric, tolerance, cancellationToken, trackLineage: true, out var bendLineage) is { } bend &&
            bendLineage is { } mapped)
            return (bend, mapped.Faces, mapped.Edges);
        if (_faces.Length == 3 && !symmetric &&
            TryThickenClosedToroidalBendCup(thickness, symmetric, tolerance, cancellationToken, trackLineage: true, out var cupLineage) is { } cup &&
            cupLineage is { } cupOrigins)
            return (cup, cupOrigins.Faces, cupOrigins.Edges);
        var body = ThickenSheetCore(thickness, symmetric, tolerance, cancellationToken, trackLineage: true, out var lineage);
        var (faces, edges) = lineage!.Read(body);
        return (body, faces, edges);
    }

    private Brep ThickenSheetCore(double thickness, bool symmetric, double? tolerance, CancellationToken cancellationToken,
        bool trackLineage, out CompactionLineage? lineage)
    {
        if (_faces.Length != 1 || IsManifoldSolid)
        {
            lineage = null;
            if (!trackLineage && !symmetric && _faces.Length == 2 && !IsManifoldSolid &&
                TryThickenInwardOrthogonalSheet(thickness, tolerance, cancellationToken) is { } corner)
                return corner;
            if (!trackLineage && !symmetric && _faces.Length == 2 && !IsManifoldSolid &&
                TryThickenSphericalSeamSheet(thickness, tolerance, cancellationToken) is { } spherical)
                return spherical;
            if (!trackLineage && !symmetric && _faces.Length == 2 && !IsManifoldSolid &&
                TryThickenBentLoftSheet(thickness, tolerance, cancellationToken) is { } loft)
                return loft;
            if (!trackLineage && !symmetric && _faces.Length == 4 && !IsManifoldSolid &&
                TryThickenLoftRing(thickness, tolerance, cancellationToken) is { } ring)
                return ring;
            if (!trackLineage && _faces.Length == 3 && !IsManifoldSolid &&
                TryThickenCylindricalBendSheet(thickness, symmetric, tolerance, cancellationToken, trackLineage: false, out _) is { } bend)
                return bend;
            if (!trackLineage && _faces.Length == 3 &&
                TryThickenClosedToroidalBendCup(thickness, symmetric, tolerance, cancellationToken, trackLineage: false, out _) is { } cup)
                return cup;
            throw new ArgumentException("Thickening requires one non-solid sheet face.");
        }
        var reach = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        if (!(reach > 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(Math.Abs(thickness) <= 1e6 && Math.Abs(thickness) >= 2 * reach))
            throw new ArgumentOutOfRangeException(nameof(thickness));
        cancellationToken.ThrowIfCancellationRequested();

        var boundary = ReadSheetWallEdges(cancellationToken);
        var first = symmetric ? OffsetFaceSheet(this, -.5 * thickness, reach, cancellationToken) : this;
        BrepFaceId? sphericalCollapseFace = !symmetric && boundary.Count > 0 ? new BrepFaceId(0) : null;
        var last = OffsetFaceSheet(this, symmetric ? .5 * thickness : thickness, reach, cancellationToken,
            sphericalCollapseFace: sphericalCollapseFace);
        RequireMatchingSheetCap(first);
        RequireMatchingSheetCap(last);
        var paired = BrepStitcher.Compose([first, last]);
        var reverseFirst = thickness > 0;
        if (boundary.Count == 0)
        {
            lineage = trackLineage ? new(paired._faces.Length, paired._edges.Length) : null;
            return BuildClosedSheetWall(paired, new(new(0), reverseFirst), new(new(1), !reverseFirst), reach, cancellationToken);
        }
        var solid = BuildOpenSheetWalls(first, last, paired, boundary, reverseFirst, reach, cancellationToken);
        lineage = trackLineage ? new(solid._faces.Length, solid._edges.Length) : null;
        var wallIds = Enumerable.Range(2, boundary.Count).Select(i => new BrepFaceId(i)).ToArray();
        var capEdges = Enumerable.Range(0, paired._edges.Length).Select(i => new BrepEdgeId(i)).ToArray();
        var keepVertices = Enumerable.Range(0, paired._vertices.Length).Select(i => new BrepVertexId(i)).ToArray();
        // Rebuild the UV curves on each supporting plane before comparing its wall boundaries.
        var planar = solid.PromotePlanarFaces(wallIds, reach / 4, out _, cancellationToken).Body;
        var merged = planar.RemoveRedundantTopologyCore(capEdges, keepVertices, joinPlanarSplineEdges: false, cancellationToken, lineage);
        // A removed wall boundary can leave two collinear rim edges at its former end vertices.
        return merged._faces.Length < planar._faces.Length
            ? merged.RemoveRedundantTopologyCore([], [], joinPlanarSplineEdges: false, cancellationToken, lineage)
            : merged;
    }

    private static Brep BuildOpenSheetWalls(Brep first, Brep last, Brep paired,
        IReadOnlyList<BrepEdgeUse> boundary, bool reverseFirst, double reach, CancellationToken cancellationToken)
    {
        var outward = new List<BrepFaceUse>(paired._faces.Length + boundary.Count);
        for (var i = 0; i < first._faces.Length; i++)
            outward.Add(new(new(i), reverseFirst));
        for (var i = 0; i < last._faces.Length; i++)
            outward.Add(new(new(first._faces.Length + i), !reverseFirst));
        var vertices = paired._vertices;
        var edges = new List<BrepEdge>(paired._edges);
        var loops = new List<BrepLoop>(paired._loops);
        var faces = new List<BrepFace>(paired._faces);
        var walls = new OpenSheetWalls(vertices, edges, loops, faces, outward, reach);
        foreach (var trim in boundary)
        {
            cancellationToken.ThrowIfCancellationRequested();
            walls.Add(trim, new(first._edges.Length + trim.Edge.Index), reverseFirst);
        }

        var sides = outward.ToArray();
        var solid = new Brep(vertices, [.. edges], [.. loops], [.. faces],
            [new(new(0), sides), new(new(1), Array.ConvertAll(sides, side => side with { IsReversed = !side.IsReversed }))],
            [new(true, [new(0)]), new(false, [new(1)])], reach);
        if (!solid.IsManifoldSolid || solid.CheckTopology(cancellationToken).Length != 0 ||
            solid.GetShellVolumeSign(sides) <= 0)
            throw new InvalidOperationException("The thickened sheet could not be assembled as a closed solid.");
        return solid;
    }

    // A corner may have two different displaced vertices. Share a ruling only when both ends agree.
    private sealed class OpenSheetWalls(IReadOnlyList<BrepVertex> vertices, List<BrepEdge> edges, List<BrepLoop> loops,
        List<BrepFace> faces, List<BrepFaceUse> outward, double reach)
    {
        private readonly Dictionary<(BrepVertexId From, BrepVertexId To), BrepEdgeId> _connectors = [];

        internal BrepEdgeId Connector(BrepVertexId from, BrepVertexId to) => _connectors[(from, to)];

        internal void Add(BrepEdgeUse trim, BrepEdgeId oppositeId, bool reverseFirst)
        {
            var edge = edges[trim.Edge.Index];
            var opposite = edges[oppositeId.Index];
            var sections = BSplineCurve.MakeCompatible([ReadWallSection(edge), ReadWallSection(opposite)], knotTolerance: 0);
            var wall = BSplineSurface.CreateRuledBand(sections[0], sections[1]).SwapUV();
            var domain = wall.ActiveSurfaceBounds.U;
            var startWall = ReadConnector(edge.StartVertex, opposite.StartVertex, upper: false);
            var endWall = ReadConnector(edge.EndVertex, opposite.EndVertex, upper: true);
            var slot = new BrepLoopId(loops.Count);
            loops.Add(new BrepLoop(new BrepEdgeUse[]
            {
                new(trim.Edge, false, RailTrim(domain, 0, edge.Interval)),
                new(endWall, false, ConnectorTrim(domain.Max, upper: true)),
                new(oppositeId, true, RailTrim(domain, 1, opposite.Interval)),
                new(startWall, true, ConnectorTrim(domain.Min, upper: false)),
            }));
            outward.Add(new(new(faces.Count), !(trim.IsReversed ^ reverseFirst)));
            faces.Add(new(wall, [slot]));

            BrepEdgeId ReadConnector(BrepVertexId? source, BrepVertexId? target, bool upper)
            {
                if (source is not { } a || target is not { } b)
                    throw new NotSupportedException("A boundary edge requires endpoint vertices.");
                var p = vertices[a.Index].Point;
                var q = vertices[b.Index].Point;
                var gap = Math.Max(EndpointGap(p, sections[0], upper), EndpointGap(q, sections[1], upper));
                if (gap > reach)
                    throw new ArithmeticException("A wall connector does not agree with the cap vertices.");
                if (_connectors.TryGetValue((a, b), out var existing))
                {
                    var connector = edges[existing.Index];
                    edges[existing.Index] = connector with { Tolerance = Math.Max(connector.Tolerance, gap) };
                    return existing;
                }
                if (!LineSegment3d.TryCreate(p, q, out var line))
                    throw new InvalidOperationException("The cap offsets coincide at a boundary vertex.");
                var id = new BrepEdgeId(edges.Count);
                _connectors.Add((a, b), id);
                edges.Add(new(line, new(0, 1), a, b) { Tolerance = gap });
                return id;
            }

            BSplineCurve ConnectorTrim(double u, bool upper)
            {
                // Inverting the homogeneous linear ruling keeps the canonical straight edge
                // affine in space, even when adjacent walls use different endpoint weights.
                var startWeight = EndpointWeight(sections[0], upper);
                var endWeight = EndpointWeight(sections[1], upper);
                return new(1, [new(u, 0, 0), new(u, 1, 0)], [0, 0, 1, 1], [endWeight, startWeight]);
            }
        }
    }

    private static Brep BuildClosedSheetWall(Brep paired, BrepFaceUse first, BrepFaceUse last, double tolerance,
        CancellationToken cancellationToken)
    {
        var firstSign = paired.GetShellVolumeSign([first]);
        var lastSign = paired.GetShellVolumeSign([last]);
        if (firstSign == 0 || lastSign != -firstSign)
            throw new InvalidOperationException("The closed caps do not have complementary shell orientations.");
        var (outer, inner) = firstSign > 0 ? (first, last) : (last, first);
        return BuildNestedWall(paired, [outer], [[inner]], tolerance, cancellationToken);
    }

    private static Brep BuildNestedWall(Brep paired, BrepFaceUse[] exteriorSide, BrepFaceUse[][] cavitySides,
        double tolerance, CancellationToken cancellationToken)
    {
        var shells = new BrepShell[2 + 2 * cavitySides.Length];
        var regions = new BrepRegion[2 + cavitySides.Length];
        var materialShells = new BrepShellId[1 + cavitySides.Length];
        shells[0] = new(new(0), exteriorSide);
        shells[1] = new(new(1), Array.ConvertAll(exteriorSide, Reverse));
        regions[0] = new(true, [new(0)]);
        materialShells[0] = new(1);
        for (var i = 0; i < cavitySides.Length; i++)
        {
            var side = cavitySides[i];
            var shell = 2 + 2 * i;
            shells[shell] = new(new(1), Array.ConvertAll(side, Reverse));
            shells[shell + 1] = new(new(2 + i), side);
            materialShells[i + 1] = new(shell);
            regions[2 + i] = new(false, [new(shell + 1)], isVoid: true);
        }
        regions[1] = new(false, materialShells);
        var solid = new Brep(paired._vertices, paired._edges, paired._loops, paired._faces, shells, regions, tolerance);
        var containment = new ShellContainmentSearch(solid, cancellationToken);
        if (!solid.IsManifoldSolid || solid.CheckTopology(cancellationToken).Length != 0 ||
            materialShells.Skip(1).Any(shell => containment.Classify(shell, new(1)) != BrepShellContainment.DirectlyInside))
            throw new InvalidOperationException("The offset boundaries could not be assembled into a nested solid.");
        return solid;

        static BrepFaceUse Reverse(BrepFaceUse use) => use with { IsReversed = !use.IsReversed };
    }

    private List<BrepEdgeUse> ReadSheetWallEdges(CancellationToken cancellationToken)
    {
        var counts = new int[_edges.Length];
        var occurrences = new BrepEdgeUse[_edges.Length];
        foreach (var id in _faces[0].Loops)
        foreach (var use in GetLoop(id).Edges)
        {
            counts[use.Edge.Index]++;
            occurrences[use.Edge.Index] = use;
        }
        var result = new List<BrepEdgeUse>();
        for (var i = 0; i < counts.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (counts[i] == 1)
                result.Add(occurrences[i]);
            else if (counts[i] != 2)
                throw new ArgumentException("A sheet edge must be a boundary or a seam.");
        }
        return result;
    }

    private void RequireMatchingSheetCap(Brep cap)
    {
        if (cap._faces.Length != 1 || cap._edges.Length != _edges.Length || cap._vertices.Length != _vertices.Length ||
            cap._loops.Length != _loops.Length || !cap._faces[0].Loops.SequenceEqual(_faces[0].Loops))
            throw new NotSupportedException("The offset changes the sheet boundary topology.");
        for (var i = 0; i < _edges.Length; i++)
            if (cap._edges[i].StartVertex != _edges[i].StartVertex || cap._edges[i].EndVertex != _edges[i].EndVertex)
                throw new NotSupportedException("The offset changes which vertices bound a sheet edge.");
        for (var i = 0; i < _loops.Length; i++)
        {
            var loop = _loops[i];
            var other = cap._loops[i];
            if (loop.TrimCount != other.TrimCount || loop.Vertex != other.Vertex)
                throw new NotSupportedException("The offset changes a sheet loop.");
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var a = loop.GetTrim(j);
                var b = other.GetTrim(j);
                if (a.Edge != b.Edge || a.SingularVertex != b.SingularVertex || a.IsReversed != b.IsReversed)
                    throw new NotSupportedException("The offset changes a sheet trim's correspondence.");
            }
        }
    }

    private static BSplineCurve ReadWallSection(BrepEdge edge) =>
        BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval)?.Reparameterize(new(0, 1)) ??
        throw new NotSupportedException("A thickened boundary requires an exact affine spline representation.");

    private static BSplineCurve2d RailTrim(ParameterInterval u, double v, ParameterInterval rail) =>
        new(1, [new(u.Min, v), new(u.Max, v)], [rail.Min, rail.Min, rail.Max, rail.Max]);

    private static double EndpointWeight(BSplineCurve section, bool upper) =>
        section.Weights.IsEmpty ? 1 : upper ? section.Weights[^1] : section.Weights[0];

    private static double EndpointGap(Point3d vertex, BSplineCurve section, bool upper)
    {
        var point = upper ? section.ControlPoints[^1] : section.ControlPoints[0];
        return vertex == point ? 0 : vertex.TryGetDistance(point, out var gap)
            ? Math.BitIncrement(gap.Value + gap.ErrorBound)
            : double.PositiveInfinity;
    }
}
