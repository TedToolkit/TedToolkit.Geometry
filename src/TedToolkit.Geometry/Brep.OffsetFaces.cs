// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the local support move and closed-wall cleanup in SolidCore's offset/offset_faces.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Moves selected faces along their outward normals and extends or trims the adjoining faces.</summary>
    /// <param name="faces">Distinct face IDs from this snapshot.</param>
    /// <param name="distance">The signed nonzero distance in model units, with magnitude at most 1e6.</param>
    /// <param name="tolerance">The positive modeling tolerance, or the body tolerance when positive.</param>
    /// <param name="cancellationToken">Cancels clearance checks and construction.</param>
    /// <returns>A new outward solid with the displaced supports.</returns>
    /// <remarks>Supports convex planar solids, circular cylinders and frusta with disk caps, and parallel face
    /// moves on planar solids where the adjoining supports extend along the move direction.
    /// A rectangular end can move outward along four straight planar sides when the retained features clear the move.
    /// The parallel caps of a certified prism with a cylindrical through bore can move along the prism axis.
    /// The outer wall of a certified coaxial circular tube can move radially between its stationary annular caps.
    /// An inward cylindrical wall move can pass both rim notches of an equal-radius pocket and plug
    /// when the pocket closes before the new wall and both cylinder seams remain on their exposed arcs.
    /// The sole face of a certified closed sphere can move radially while retaining its meridian and poles.
    /// A planar cap on a certified spherical cell can move along its normal between the sphere's poles.
    /// The flat of a certified rounded spherical cell can move with both halves of its constant-radius round.
    /// Both lands and flanks of a straight-profile screw thread can move together, including a circular
    /// end round, between a fixed shoulder and a selected or stationary end plane.
    /// Moving only part of a partitioned planar support creates walls along the stationary fragments,
    /// including bounded curved partitions inside a convex planar body.
    /// Independent constant-radius rounds on a rectangular solid and a circular round on a moved
    /// cylindrical wall follow the offset.
    /// The crown of a rectangular solid with four equal, mitred top rounds can move as a unit.
    /// An inward move can consume the four straight side walls when the round rails reach the opposite plane together.
    /// A further inward move can trim the translated round supports at the opposite plane while the crown remains separated from it.
    /// The source snapshot and its face IDs remain valid.</remarks>
    /// <exception cref="ArgumentException">The selection is empty or repeated, or the body is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID, distance or tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">There is no room, no selected face moves, or the result is invalid.</exception>
    /// <exception cref="BrepOffsetPastSideException">A planar cap moves beyond the proved reach of its spherical side.</exception>
    /// <exception cref="NotSupportedException">The neighboring support cannot be extended by this operation.</exception>
    /// <exception cref="ArithmeticException">The move exceeds the available coordinate precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep OffsetFaces(ReadOnlySpan<BrepFaceId> faces, double distance, double? tolerance = null,
        CancellationToken cancellationToken = default) => OffsetFacesCore(faces, distance, tolerance, cancellationToken);

    internal (Brep Body, int[][] Faces, int[][] Edges) OffsetFacesWithLineage(ReadOnlySpan<BrepFaceId> faces, double distance,
        double? tolerance, CancellationToken cancellationToken)
    {
        var lineage = new SupportOffsetLineage();
        var body = OffsetFacesCore(faces, distance, tolerance, cancellationToken, lineage);
        if (lineage.Faces is null || lineage.Edges is null)
            throw new NotSupportedException("This face-move construction does not report exact topology origins.");
        return (body, lineage.Faces, lineage.Edges);
    }

    private Brep OffsetFacesCore(ReadOnlySpan<BrepFaceId> faces, double distance, double? tolerance,
        CancellationToken cancellationToken, SupportOffsetLineage? lineage = null)
    {
        if (!(Math.Abs(distance) is > 0 and <= 1e6))
            throw new ArgumentOutOfRangeException(nameof(distance));
        var reach = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        if (!(reach > 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (faces.IsEmpty)
            throw new ArgumentException("Select at least one face.", nameof(faces));
        var stationary = new bool[_faces.Length];
        Array.Fill(stationary, true);
        foreach (var face in faces)
        {
            if ((uint)face.Index >= stationary.Length)
                throw new ArgumentOutOfRangeException(nameof(faces));
            if (!stationary[face.Index])
                throw new ArgumentException("A face may only be selected once.", nameof(faces));
            stationary[face.Index] = false;
        }
        cancellationToken.ThrowIfCancellationRequested();
        if (!IsManifoldSolid || GetMaterialCensus() != (1, 0))
            throw new NotSupportedException("Offsetting faces requires one solid with a single exterior boundary.");

        if (faces.Length >= 4 && TryOffsetThread(stationary, distance, reach, cancellationToken) is { } thread)
        {
            lineage?.Set(Enumerable.Range(0, _faces.Length).Select(i => new[] { i }).ToArray(),
                Enumerable.Range(0, _edges.Length).Select(i => new[] { i }).ToArray());
            return CheckDisplacedBoundary(thread);
        }

        if (faces.Length == 1 && ReadShellSphere() is { } sphere &&
            (_faces[0].SurfaceLabel is null || _faces[0].SurfaceLabel is SphereFaceLabel label &&
                label.Frame == sphere.Frame && label.Radius == sphere.Radius))
        {
            var movedSphere = OffsetSolidCore(distance, reach, requireSourceResolution: false, cancellationToken);
            if (movedSphere.HasNoTopology())
                throw new InvalidOperationException("The selected spherical offset consumes the boundary.");
            // The spherical offset scales the existing topology, including both uses of its only edge.
            lineage?.Set([[0]], [[0]]);
            return movedSphere;
        }

        if (lineage is null && faces.Length == 1 && ReadSphericalPlanarCapMove(faces[0], reach) is { } spherical)
        {
            if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
                throw new ArgumentException("Offsetting faces requires a valid outward solid.");
            return CheckDisplacedBoundary(MoveSphericalPlanarCap(spherical, faces[0], distance, reach,
                Tolerance > 0 ? Tolerance : reach));
        }

        if (faces.Length == 1 && TryMoveRoundedSphericalFlat(faces[0], distance, reach, cancellationToken, lineage) is { } roundedFlat)
            return CheckDisplacedBoundary(roundedFlat);

        if (faces.Length == 1 && TryOffsetAnnularCylinderWall(faces[0], distance, reach, cancellationToken, lineage) is { } annular)
            return CheckDisplacedBoundary(annular);

        if (distance < 0 && faces.Length == 1 &&
            TryOffsetWallPastRimNotches(faces[0], distance, reach, cancellationToken, lineage) is { } cleared)
            return CheckDisplacedBoundary(cleared);

        if (distance < 0 && faces.Length == 1 && TryMoveMitredCrown(faces[0]) is { } inwardCrown)
        {
            if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
                throw new ArgumentException("Offsetting faces requires a valid outward solid.");
            return CheckDisplacedBoundary(inwardCrown);
        }

        var conic = ReadCappedConic(reach, cancellationToken);
        if (distance < 0)
        {
            var otherFaces = Enumerable.Range(0, stationary.Length).Where(index => stationary[index])
                .Select(index => new BrepFaceId(index)).ToArray();
            RequireInwardClearance(-distance, otherFaces, cancellationToken);
        }
        else if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new ArgumentException("Offsetting faces requires a valid outward solid.");

        var moved = conic is null ? MoveWithPlanarRounds(faces, distance, reach, cancellationToken, lineage)
                ?? MoveWithRingRound(faces, distance, reach, cancellationToken, lineage)
                ?? TryMoveCurvedPartitions(faces, stationary, distance, reach, cancellationToken, lineage)
                ?? TryOffsetRetainedBoreCaps(faces, stationary, distance, reach, cancellationToken, lineage)
                ?? (distance > 0 && faces.Length == 1 ? TryMoveOutwardEnd(faces[0]) : null)
                ?? OffsetPlanarFaces(faces, stationary, distance, reach, cancellationToken, lineage)
            : BuildConicOffsetCell(conic, stationary, distance, reach).Transform(Transform3d.FromFrame(conic.Axis));
        if (conic is not null)
            lineage?.ReadConic(conic);
        return CheckDisplacedBoundary(moved);

        Brep? TryMoveOutwardEnd(BrepFaceId face) =>
            TryMoveMitredCrown(face) ?? (lineage is null
                ? TryOffsetCylindricalNotch(face, distance, reach, cancellationToken)
                    ?? TryExtendPlanarEndPastDistantFeatures(face, distance, reach, cancellationToken)
                : null);

        Brep? TryMoveMitredCrown(BrepFaceId face)
        {
            if (TryOffsetMitredCrown(face, distance, reach, cancellationToken) is not { } crown)
                return distance < 0 ? TryOffsetMitredCrownAtBase(face, distance, reach, cancellationToken, lineage) : null;
            // The crown constructor maps copied geometry at each source index and reuses boundary topology.
            lineage?.Set(Enumerable.Range(0, _faces.Length).Select(i => new[] { i }).ToArray(),
                Enumerable.Range(0, _edges.Length).Select(i => new[] { i }).ToArray());
            return crown;
        }

        Brep CheckDisplacedBoundary(Brep candidate)
        {
            if (candidate.GetMaterialCensus() != (1, 0) ||
                !candidate.HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
                throw new InvalidOperationException($"The displaced faces do not enclose one outward solid " +
                    $"({candidate.CheckOutwardSolid(cancellationToken: cancellationToken).Status}).");
            return candidate;
        }
    }

    private Brep OffsetPlanarFaces(ReadOnlySpan<BrepFaceId> faces, bool[] stationary, double distance, double tolerance,
        CancellationToken cancellationToken, SupportOffsetLineage? lineage = null)
    {
        var (origin, resolution) = ReadPlanarCellFrame(distance, tolerance);
        var supports = ReadPlanarFaceSupports(stationary, origin, resolution, cancellationToken, allowHoles: true);
        if (Math.Abs(distance) <= resolution)
            throw new InvalidOperationException("The selected displacement cannot be resolved.");
        Brep result;
        var groups = lineage is null ? null : new int[supports.Length];
        if (IsConvexCell(supports, origin, resolution, cancellationToken) &&
            GroupCoincidentSupports(supports, resolution, groups) is { } grouped)
        {
            List<int>? emittedSupports = lineage is null ? null : [];
            result = BrepPrimitives.BuildPlanarCell(grouped, origin, distance, tolerance, resolution, cancellationToken, emittedSupports);
            lineage?.ReadPlanar(this, result, groups!, emittedSupports!);
        }
        else
        {
            result = MoveParallelPlanarFaces(faces, supports, distance, tolerance, resolution, cancellationToken);
        }

        var resultSupports = result.ReadPlanarFaceSupports(new bool[result._faces.Length], origin, 4 * resolution, cancellationToken,
            allowHoles: true);
        foreach (var face in faces)
        {
            var target = supports[face.Index];
            if (resultSupports.Any(found => found.Normal.Dot(target.Normal) > 0 &&
                found.Normal.Cross(target.Normal).Length <= Math.ScaleB(1, -42) &&
                Math.Abs(found.Level - (target.Level + distance)) <= 4 * resolution))
            {
                if (lineage is { Faces: null })
                    ReadSweptPlanarLineage(result, supports, resultSupports, origin, distance, 4 * resolution, lineage, cancellationToken);
                return result;
            }
        }
        throw new InvalidOperationException("No selected face remains on its displaced support.");
    }

    private sealed class SupportOffsetLineage
    {
        internal int[][]? Faces { get; private set; }
        internal int[][]? Edges { get; private set; }

        internal SupportOffsetLineage() { }

        internal SupportOffsetLineage(int[][] faces, int[][] edges) => (Faces, Edges) = (faces, edges);

        internal void Set(int[][] faces, int[][] edges) => (Faces, Edges) = (faces, edges);

        internal void ReadSelection(bool[] keep, Dictionary<BrepEdgeId, BrepEdgeId> edgeMap, int edgeCount,
            BrepFaceId? temporaryCapSource, IEnumerable<BrepEdgeId>? generatedEdges = null)
        {
            Faces = [..Enumerable.Range(0, keep.Length).Where(i => keep[i])
                .Select(i => new[] { i == keep.Length - 1 && temporaryCapSource is { } source ? source.Index : i })];
            Edges = new int[edgeCount][];
            foreach (var (before, after) in edgeMap)
                Edges[after.Index] = generatedEdges?.Contains(before) == true ? [] : [before.Index];
        }

        internal SupportOffsetLineage From(SupportOffsetLineage prior) =>
            new(Expand(Faces!, prior.Faces!), Expand(Edges!, prior.Edges!));

        private static int[][] Expand(int[][] indices, int[][] prior) =>
            Array.ConvertAll(indices, sources => sources.SelectMany(i => prior[i]).Distinct().Order().ToArray());

        internal void ReadConic(CappedConic source)
        {
            // CreateConicSolid emits the flank before the caps, and both rims before the seam.
            Faces = [[source.Wall.Index], [source.Bottom.Index], [source.Top.Index]];
            Edges = [[source.Band.ContactRim.Edge.Index], [source.Band.FarRim.Edge.Index], [source.Band.Seam.Index]];
        }

        internal void ReadPlanar(Brep source, Brep result, int[] groups, List<int> emittedSupports)
        {
            // A rebuilt edge is the intersection of the support groups of its incident faces.
            var bySupport = new Dictionary<(int, int), List<int>>();
            for (var i = 0; i < source._edges.Length; i++)
            {
                var uses = source.GetRadialEdgeUses(new(i));
                if (uses.Length != 2)
                    continue;
                var a = groups[uses[0].Face.Index];
                var b = groups[uses[1].Face.Index];
                if (a == b)
                    continue;
                var key = Order(a, b);
                if (!bySupport.TryGetValue(key, out var origins))
                    bySupport.Add(key, origins = []);
                origins.Add(i);
            }

            Faces = new int[result._faces.Length][];
            var members = Enumerable.Range(0, groups.Length).ToLookup(id => groups[id]);
            for (var i = 0; i < Faces.Length; i++)
                Faces[i] = members[emittedSupports[i]].ToArray();
            Edges = new int[result._edges.Length][];
            for (var i = 0; i < Edges.Length; i++)
            {
                var uses = result.GetRadialEdgeUses(new(i));
                Edges[i] = uses.Length == 2 && bySupport.TryGetValue(Order(emittedSupports[uses[0].Face.Index],
                    emittedSupports[uses[1].Face.Index]), out var origins) ? origins.ToArray() : [];
            }
        }

        private static (int, int) Order(int a, int b) => a < b ? (a, b) : (b, a);
    }

    private Brep MoveParallelPlanarFaces(ReadOnlySpan<BrepFaceId> faces, PlanarCellSupport[] supports, double distance,
        double tolerance, double resolution, CancellationToken cancellationToken)
    {
        var axis = supports[faces[0].Index].Normal;
        var angularNoise = Math.ScaleB(1, -40);
        var groups = new List<(PlanarCellSupport Plane, List<BrepFaceId> Faces)>();
        foreach (var face in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var support = supports[face.Index];
            if (support.Normal.Cross(axis).Length > angularNoise)
                throw new NotSupportedException("The selected faces for a swept offset must have parallel supports.");
            var index = groups.FindIndex(group => group.Plane.IsCoincidentWith(support, resolution));
            if (index < 0)
                groups.Add((support, [face]));
            else
                groups[index].Faces.Add(face);
        }
        // Retain the original selection in the footprints. The solid used for the Boolean need
        // only keep its geometric boundaries, including any corners left by earlier steps.
        var moved = RemoveRedundantTopologyCore([], [], joinPlanarSplineEdges: true, cancellationToken);
        foreach (var (plane, selected) in groups)
        {
            var perimeter = new Dictionary<BrepEdgeId, (BrepFaceId Face, BrepEdgeUse Use)>();
            foreach (var face in selected)
                foreach (var loop in GetFace(face).Loops)
                    foreach (var use in GetLoop(loop).Edges)
                        // A seam between two moved faces belongs to the interior of the footprint.
                        if (!perimeter.Remove(use.Edge))
                            perimeter.Add(use.Edge, (face, use));

            var corners = ReadSweepFootprintCorners(perimeter.Keys, cancellationToken);
            var profile = new BSplineCurve[perimeter.Count];
            var index = 0;
            foreach (var (face, use) in perimeter.Values)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = GetEdge(use.Edge);
                foreach (var radial in GetRadialEdgeUses(use.Edge))
                    if (radial.Face != face && Math.Abs(supports[radial.Face.Index].Normal.Dot(axis)) > angularNoise &&
                        !plane.IsCoincidentWith(supports[radial.Face.Index], resolution))
                        throw new NotSupportedException("A neighboring face cannot be continued by a parallel sweep.");
                var from = Corner(edge.StartVertex!.Value);
                var to = Corner(edge.EndVertex!.Value);
                profile[index++] = (use.IsReversed ? new LineSegment3d(to, from) : new LineSegment3d(from, to)).ToBSplineCurve();
            }
            // Extrusion closes the gap at each stationary coplanar neighbor and follows the perpendicular supports.
            var change = BrepPrimitives.CreateLinearSweep(profile, plane.Normal, distance, tolerance: tolerance)
                .RemoveRedundantTopologyCore([], [], joinPlanarSplineEdges: true, cancellationToken);
            moved = Boolean(moved, change, distance > 0 ? BrepBooleanOperation.Union : BrepBooleanOperation.Difference,
                tolerance, cancellationToken);

            Point3d Corner(BrepVertexId id) => corners.TryGetValue(id, out var point) ? point : GetVertex(id).Point;
        }
        var compacted = moved.RemoveRedundantTopologyCore([], [], joinPlanarSplineEdges: true, cancellationToken);
        var unslit = compacted.RemovePlanarOffsetSlits(cancellationToken);
        return ReferenceEquals(compacted, unslit) ? compacted
            : unslit.RemoveRedundantTopologyCore([], [], joinPlanarSplineEdges: true, cancellationToken);
    }

    private Dictionary<BrepVertexId, Point3d> ReadSweepFootprintCorners(IEnumerable<BrepEdgeId> perimeter,
        CancellationToken cancellationToken)
    {
        var stars = new Dictionary<BrepVertexId, List<BrepEdge>>();
        foreach (var id in perimeter)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            Add(edge.StartVertex!.Value, edge);
            Add(edge.EndVertex!.Value, edge);
        }
        var corners = new Dictionary<BrepVertexId, Point3d>();
        foreach (var (id, edges) in stars)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (edges.Count != 2 || !TryLine(edges[0], out var first) || !TryLine(edges[1], out var second))
                continue;
            var vertex = GetVertex(id);
            var a = Endpoint(edges[0]);
            var b = Endpoint(edges[1]);
            if (a == vertex.Point && b == vertex.Point || !a.IsFinite || !b.IsFinite ||
                OnLine(vertex.Point, first) && OnLine(vertex.Point, second))
                continue;

            // At a toleranced corner, a rounded parameter of one edge can miss the other line
            // by one floating-point step. Retain an actual end on both carriers for the sweep.
            var useFirst = Accepts(a, b, edges[1].Tolerance);
            var useSecond = Accepts(b, a, edges[0].Tolerance);
            if (useFirst != useSecond || a == b && useFirst)
                corners.Add(id, useFirst ? a : b);

            Point3d Endpoint(BrepEdge edge) =>
                edge.Curve.Evaluate(edge.StartVertex == id ? edge.Interval.Min : edge.Interval.Max);

            bool Accepts(Point3d point, Point3d other, double edgeTolerance) =>
                Adjacent(point.X, vertex.Point.X) && Adjacent(point.Y, vertex.Point.Y) && Adjacent(point.Z, vertex.Point.Z) &&
                point.OffsetFrom(vertex.Point).Length <= vertex.Tolerance && point.OffsetFrom(other).Length <= edgeTolerance &&
                OnLine(point, first) && OnLine(point, second);
        }
        return corners;

        void Add(BrepVertexId id, BrepEdge edge)
        {
            if (GetVertex(id).Tolerance <= 0)
                return;
            if (!stars.TryGetValue(id, out var edges))
                stars.Add(id, edges = []);
            edges.Add(edge);
        }

        static bool Adjacent(double value, double origin) =>
            value >= Math.BitDecrement(origin) && value <= Math.BitIncrement(origin);

        static bool TryLine(BrepEdge edge, out LineSegment3d line)
        {
            line = edge.Curve switch
            {
                LineSegment3d segment => segment,
                BSplineCurve { Degree: 1, ControlPoints.Length: 2 } spline =>
                    new(spline.ControlPoints[0], spline.ControlPoints[1]),
                _ => default,
            };
            return line.Start != line.End && line.Start.IsFinite && line.End.IsFinite;
        }

        static bool OnLine(Point3d p, LineSegment3d line) =>
            ExactVectorAlignment.HaveSameAffineParameter(p.X, line.Start.X, line.End.X, p.Y, line.Start.Y, line.End.Y) &&
            ExactVectorAlignment.HaveSameAffineParameter(p.Y, line.Start.Y, line.End.Y, p.Z, line.Start.Z, line.End.Z) &&
            ExactVectorAlignment.HaveSameAffineParameter(p.Z, line.Start.Z, line.End.Z, p.X, line.Start.X, line.End.X);
    }
}
