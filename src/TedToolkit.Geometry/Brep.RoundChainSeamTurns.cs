// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the seam continuation and placement decisions of blend/blend_corner/rollover.rs.

namespace TedToolkit.Geometry;

/// <summary>A new angular chart for a cylinder whose seam interrupts a round chain.</summary>
/// <param name="Face">The cylindrical face in the source body.</param>
/// <param name="Surface">The same cylindrical support with its angular origin moved to the new seam.</param>
/// <param name="Seam">The angle and uncovered interval in the original angular chart, in radians.</param>
/// <param name="Guides">The original guide arcs on this cylinder, including continuations across its seam.</param>
public sealed record BrepRoundChainSeamTurn(BrepFaceId Face, CylinderSurface3d Surface, ClosedSurfaceSeam Seam,
    IReadOnlyList<BrepEdgeId> Guides)
{
    internal bool HasWholeJointSection { get; init; }
}

public sealed partial class Brep
{
    private const int RoundSeamContinuationLimit = 64;

    /// <summary>Finds cylinder seams to move before building rounds along a connected rim.</summary>
    /// <remarks>A seam is eligible when the round contact at a seam joint is on or outside the planar end face.
    /// The participating arcs must have the same radius and leave a gap in the cylinder's angular coverage.
    /// This query reads the source topology and reports the new chart without editing the body.
    /// It recognizes analytic cylinder labels and planar end faces perpendicular to the cylinder axis.</remarks>
    /// <param name="rounds">The distinct guide edges and their finite positive round radii.</param>
    /// <param name="tangencyToleranceRadians">Angular tolerance for rim continuation and end-face alignment, in [0, π/2).</param>
    /// <param name="cancellationToken">Cancels the topology and geometry queries.</param>
    /// <returns>One proposed seam per eligible cylinder.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID, radius, or angular tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">An edge occurs more than once.</exception>
    /// <exception cref="OperationCanceledException">The query was canceled.</exception>
    public BrepRoundChainSeamTurn[] PlanRoundChainSeamTurns(ReadOnlySpan<BrepEdgeRound> rounds,
        double tangencyToleranceRadians = BatchRolloverTangency, CancellationToken cancellationToken = default) =>
        ReadRoundChainSeamTurns(rounds, tangencyToleranceRadians, requireIncompleteSection: true, cancellationToken);

    internal BrepRoundChainSeamTurn[] PlanRoundChainSeamRetry(ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken) =>
        ReadRoundChainSeamTurns(rounds, BatchRolloverTangency, requireIncompleteSection: false, cancellationToken);

    private BrepRoundChainSeamTurn[] ReadRoundChainSeamTurns(ReadOnlySpan<BrepEdgeRound> rounds, double tangencyToleranceRadians,
        bool requireIncompleteSection, CancellationToken cancellationToken)
    {
        if (!(tangencyToleranceRadians >= 0 && tangencyToleranceRadians < Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(tangencyToleranceRadians));
        cancellationToken.ThrowIfCancellationRequested();
        var radii = new Dictionary<BrepEdgeId, double>();
        var rims = new Dictionary<BrepEdgeId, RoundCylinderRim>();
        var sideTolerance = Math.Sin(tangencyToleranceRadians);
        foreach (var round in rounds)
        {
            cancellationToken.ThrowIfCancellationRequested();
            RequireEdgeForQuery(round.Edge);
            if (!(round.Radius > 0 && double.IsFinite(round.Radius)))
                throw new ArgumentOutOfRangeException(nameof(rounds), "Round radii must be finite and positive.");
            if (!radii.TryAdd(round.Edge, round.Radius))
                throw new ArgumentException("The round guides must be distinct.", nameof(rounds));
            if (ReadRoundCylinderRim(round.Edge, sideTolerance) is { } rim)
                rims.Add(round.Edge, rim);
        }
        if (rims.Count == 0)
            return [];

        var incident = new Dictionary<BrepVertexId, List<BrepEdgeId>>();
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge.StartVertex is { } start)
                AddIncident(start, new(i));
            if (edge.EndVertex is { } end && edge.StartVertex != end)
                AddIncident(end, new(i));
        }

        var divided = new HashSet<BrepFaceId>();
        var incomplete = new HashSet<BrepFaceId>();
        foreach (var round in rounds)
        {
            if (!rims.TryGetValue(round.Edge, out var rim))
                continue;
            var edge = GetEdge(round.Edge);
            Follow(edge.StartVertex, round, rim);
            Follow(edge.EndVertex, round, rim);
        }

        var turns = new List<BrepRoundChainSeamTurn>();
        foreach (var group in rims.GroupBy(pair => pair.Value.WallUse.Face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!divided.Contains(group.Key) || requireIncompleteSection && !incomplete.Contains(group.Key))
                continue;
            var guides = group.Select(pair => pair.Key).ToArray();
            var radius = radii[guides[0]];
            if (guides.Any(edge => radii[edge] != radius))
                continue;
            var loops = new List<IReadOnlyList<SurfaceBoundaryEdge>>(guides.Length);
            foreach (var id in guides)
            {
                var guide = GetEdge(id);
                loops.Add([new(guide.Curve, guide.Interval), new(guide.Curve, guide.Interval, IsReversed: true)]);
            }
            try
            {
                var placement = SurfaceSeams.PlaceInWidestGap(group.First().Value.Cylinder, loops, Tolerance);
                if (placement.Sweep.Gap.HasValue && placement.Surface is CylinderSurface3d turned)
                    turns.Add(new(group.Key, turned, placement.Sweep, Array.AsReadOnly(guides))
                    {
                        HasWholeJointSection = !incomplete.Contains(group.Key),
                    });
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                // An unmeasurable guide window cannot justify moving the seam.
            }
        }
        return [.. turns];

        void AddIncident(BrepVertexId vertex, BrepEdgeId edge)
        {
            if (!incident.TryGetValue(vertex, out var ids))
                incident.Add(vertex, ids = []);
            ids.Add(edge);
        }

        void Follow(BrepVertexId? vertex, BrepEdgeRound round, RoundCylinderRim rim)
        {
            var current = round.Edge;
            var wall = rim.WallUse.Face;
            for (var step = 0; step < RoundSeamContinuationLimit && vertex is { } joint; step++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var adjoining = incident[joint];
                if (adjoining.Count != 3 || GetEdge(current).StartVertex == GetEdge(current).EndVertex)
                    break;
                var next = FindRoundGuideAcrossCylinderSeam(adjoining, joint, current, rim, tangencyToleranceRadians);
                if (next is not { } continuation)
                    break;
                divided.Add(wall);
                if (!incomplete.Contains(wall) && RoundSeamSectionLeavesEndFace(joint, current, round.Radius, rim))
                    incomplete.Add(wall);
                if (!radii.TryAdd(continuation.Edge, round.Radius))
                    break;
                rim = rim with { WallUse = continuation.Use };
                rims.Add(continuation.Edge, rim);
                var nextEdge = GetEdge(continuation.Edge);
                vertex = nextEdge.StartVertex == joint ? nextEdge.EndVertex : nextEdge.StartVertex;
                current = continuation.Edge;
            }
        }
    }

    private RoundCylinderRim? ReadRoundCylinderRim(BrepEdgeId edge, double sideTolerance)
    {
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face)
            return null;
        return Read(uses[0], uses[1].Face) ?? Read(uses[1], uses[0].Face);

        RoundCylinderRim? Read(BrepEdgeUseReference wall, BrepFaceId cap)
        {
            var cylinder = ReadSeamCylinder(GetFace(wall.Face));
            return cylinder is not null && ReadJoinPlane(GetFace(cap)) is { } plane &&
                plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal) &&
                normal.Cross(cylinder.Frame.ZAxis).Length <= sideTolerance
                ? new(cylinder, wall, cap, plane)
                : null;
        }
    }

    private (BrepEdgeId Edge, BrepEdgeUseReference Use)? FindRoundGuideAcrossCylinderSeam(List<BrepEdgeId> adjoining, BrepVertexId joint,
        BrepEdgeId edge, RoundCylinderRim rim, double angleTolerance)
    {
        (BrepEdgeId Edge, BrepEdgeUseReference Use)? continuation = null;
        var seamCount = 0;
        var wall = rim.WallUse.Face;
        foreach (var id in adjoining)
        {
            if (id == edge)
                continue;
            var uses = GetRadialEdgeUses(id);
            if (uses.Length != 2)
                return null;
            if (uses[0].Face == wall && uses[1].Face == wall && IsCylinderSeam(uses[0], uses[1]))
                seamCount++;
            else if (uses[0].Face == wall && uses[1].Face == rim.EndFace)
                continuation = (id, uses[0]);
            else if (uses[1].Face == wall && uses[0].Face == rim.EndFace)
                continuation = (id, uses[1]);
        }
        if (seamCount != 1 || continuation is not { } found)
            return null;
        var next = found.Edge;
        return GetEdge(next).StartVertex != GetEdge(next).EndVertex &&
            IsSelectedRoundContinuation(joint, edge, next, angleTolerance) ? found : null;

        bool IsCylinderSeam(BrepEdgeUseReference first, BrepEdgeUseReference second)
        {
            var support = GetFace(wall).NurbsForm;
            var side = new BrepFaceUse(wall, false);
            return (support.IsClosed(SurfaceParameterAxis.U, distanceTolerance: Tolerance) ||
                    support.IsClosed(SurfaceParameterAxis.V, distanceTolerance: Tolerance)) &&
                TryEvaluateEdgeUseUv(first, side, .5, out var a) &&
                TryEvaluateEdgeUseUv(second, side, .5, out var b) && a.Point.OffsetFrom(b.Point).Length > 1e-12;
        }
    }

    private bool RoundSeamSectionLeavesEndFace(BrepVertexId joint, BrepEdgeId id, double radius, RoundCylinderRim rim)
    {
        var edge = GetEdge(id);
        var parameter = edge.StartVertex == joint ? edge.Interval.Min : edge.Interval.Max;
        var wall = rim.WallUse.Face;
        try
        {
            var sides = LazyInitializer.EnsureInitialized(ref _outwardFaceSides, ReadOutwardSides);
            if (sides[wall.Index] is not { } reversed ||
                !TryGetEdgeUseBinormal(rim.WallUse, parameter, new(wall, reversed), out var frame))
                return false;
            var contact = GetVertex(joint).Point.Along(frame.FaceNormal, radius);
            if (!contact.IsFinite)
                return false;
            var height = contact.GetSignedProjection(rim.Plane.Origin, rim.Plane.Normal);
            return Math.Abs(height) > Tolerance ||
                ClassifyFaceUv(rim.EndFace, rim.Plane.GetParameters(contact), Tolerance).Location != BrepFacePointLocation.Interior;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private readonly record struct RoundCylinderRim(CylinderSurface3d Cylinder, BrepEdgeUseReference WallUse, BrepFaceId EndFace,
        PlanarSurface3d Plane);
}
