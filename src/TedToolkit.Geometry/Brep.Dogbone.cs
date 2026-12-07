// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/dogbone.rs.

namespace TedToolkit.Geometry;

/// <summary>The cutter and the optional direction required for explicitly selected edges.</summary>
/// <param name="Relief">The radius, style and angular limit of the cutter.</param>
/// <param name="Along">The finite nonzero direction of explicitly selected edges, in either sense.</param>
public sealed record DogboneBodyOptions(DogboneOptions Relief, Vector3d? Along = null);

/// <summary>The selected edge and the cylindrical cutter placed for it.</summary>
/// <param name="Edge">The source edge ID.</param>
/// <param name="At">The source edge midpoint.</param>
/// <param name="Cylinder">The cutter in model coordinates.</param>
public readonly record struct DogboneTool(BrepEdgeId Edge, Point3d At, DogboneCylinder Cylinder);

/// <summary>The reason a selected edge or face produced no cutter.</summary>
public enum DogboneSkipReason
{
    /// <summary>The corner geometry failed the relief test.</summary>
    Corner,
    /// <summary>The faces continue smoothly across the edge.</summary>
    Smooth,
    /// <summary>The selected edge has no straight span between distinct endpoints.</summary>
    NotStraight,
    /// <summary>The edge has fewer or more than two distinct incident face uses, or it is a seam.</summary>
    NotTwoFaces,
    /// <summary>A required face has no unambiguous outward plane.</summary>
    NotPlanar,
    /// <summary>The edge is outside the direction tolerance of the cutter axis.</summary>
    NotAlong,
    /// <summary>The picked face has no straight edge at its vertices along its normal.</summary>
    NoCorners,
}

/// <summary>One selection that yielded no cutter.</summary>
/// <param name="Edge">The skipped edge, for an edge selection.</param>
/// <param name="Face">The skipped face, for a face selection.</param>
/// <param name="At">The edge midpoint or a vertex of the face.</param>
/// <param name="Reason">The reason the selection was skipped.</param>
/// <param name="Corner">The specific relief failure when <paramref name="Reason"/> is <see cref="DogboneSkipReason.Corner"/>.</param>
public readonly record struct DogboneSkip(BrepEdgeId? Edge, BrepFaceId? Face, Point3d At, DogboneSkipReason Reason,
    DogboneReliefKind? Corner = null);

/// <summary>The cutters and skipped selections for one body snapshot.</summary>
public sealed class DogbonePlan
{
    private readonly DogboneTool[] _tools;
    private readonly DogboneSkip[] _skipped;

    internal DogbonePlan(Brep source, DogboneTool[] tools, DogboneSkip[] skipped)
    {
        Source = source;
        _tools = tools;
        _skipped = skipped;
    }

    internal Brep Source { get; }

    /// <summary>Gets one cutter per relieved edge in selection order.</summary>
    public ReadOnlySpan<DogboneTool> Tools => _tools;

    /// <summary>Gets the edges and faces that did not produce a cutter.</summary>
    public ReadOnlySpan<DogboneSkip> Skipped => _skipped;
}

public sealed partial class Brep
{
    private const double DogboneAxisTolerance = 1e-6;
    private const int MaximumDogbonePicks = 10_000;

    /// <summary>Plans reliefs for explicitly selected edges and for corners running along selected face normals.</summary>
    /// <param name="options">The cutter settings and optional direction filter for explicitly selected edges.</param>
    /// <param name="edges">Edge IDs in this snapshot.</param>
    /// <param name="faces">Face IDs in this snapshot.</param>
    /// <param name="cancellationToken">Cancels topology discovery and cutter planning.</param>
    /// <returns>The accepted cutters and the selection diagnostics.</returns>
    /// <remarks>Each edge is considered once. A selected face can take a corner skipped by the explicit direction filter.</remarks>
    /// <exception cref="ArgumentException">The axis or cutter settings are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A selection ID is invalid or either selection exceeds 10,000 entries.</exception>
    public DogbonePlan PlanDogboneReliefs(DogboneBodyOptions options, ReadOnlySpan<BrepEdgeId> edges = default,
        ReadOnlySpan<BrepFaceId> faces = default, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(options);
        DogboneReliefs.ValidateOptions(options.Relief);
        Vector3d? along = null;
        if (options.Along is { } direction)
        {
            if (!direction.TryNormalizeDirection(out var unit))
                throw new ArgumentException("The cutter axis must be finite and nonzero.", nameof(options));
            along = unit;
        }
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentOutOfRangeException.ThrowIfGreaterThan(edges.Length, MaximumDogbonePicks, nameof(edges));
        ArgumentOutOfRangeException.ThrowIfGreaterThan(faces.Length, MaximumDogbonePicks, nameof(faces));
        foreach (var edge in edges)
            if ((uint)edge.Index >= (uint)_edges.Length)
                throw new ArgumentOutOfRangeException(nameof(edges));
        foreach (var face in faces)
            RequireFaceForQuery(face);

        List<DogboneTool> tools = [];
        List<DogboneSkip> skipped = [];
        HashSet<BrepEdgeId> seen = [], offAxis = [];
        List<BrepFaceId>?[]? facesAtVertex = null;
        var outward = LazyInitializer.EnsureInitialized(ref _outwardFaceSides, ReadOutwardSides);
        foreach (var edge in edges)
        {
            if (seen.Contains(edge) || offAxis.Contains(edge))
                continue;
            if (Relieve(edge, along) == DogboneSkipReason.NotAlong)
                offAxis.Add(edge);
            else
                seen.Add(edge);
        }

        var facesSeen = new HashSet<BrepFaceId>();
        var edgesAtVertex = faces.IsEmpty ? null : ReadDogboneEdgesAtVertices(cancellationToken);
        foreach (var face in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!facesSeen.Add(face))
                continue;
            var (vertices, boundary) = GetFaceBoundary(GetFace(face));
            var at = vertices.Length != 0 ? GetVertex(vertices[0]).Point : default;
            if (ReadDogboneOutward(face, outward) is not { } normal)
            {
                skipped.Add(new(null, face, at, DogboneSkipReason.NotPlanar));
                continue;
            }

            var ownEdges = boundary.ToHashSet();
            var corners = new SortedSet<int>();
            foreach (var vertex in vertices)
                if (edgesAtVertex![vertex.Index] is { } incident)
                    foreach (var edge in incident)
                        if (!ownEdges.Contains(edge) && TryReadDogboneLine(edge, out var line) && IsAlong(line, normal))
                            corners.Add(edge.Index);

            if (corners.Count == 0)
                skipped.Add(new(null, face, at, DogboneSkipReason.NoCorners));
            foreach (var index in corners)
            {
                BrepEdgeId edge = new(index);
                if (seen.Add(edge))
                    Relieve(edge, normal);
            }
        }

        skipped.RemoveAll(skip => skip.Reason == DogboneSkipReason.NotAlong && skip.Edge is { } id && seen.Contains(id));
        return new(this, tools.ToArray(), skipped.ToArray());

        DogboneSkipReason? Relieve(BrepEdgeId id, Vector3d? axis)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            var isStraight = TryReadDogboneLine(id, out var line);
            var at = isStraight ? line.Start.Midpoint(line.End) : edge.Curve.Evaluate(edge.Interval.Midpoint);
            if (!isStraight)
                return Skip(DogboneSkipReason.NotStraight);
            if (axis is { } filter && !IsAlong(line, filter))
                return Skip(DogboneSkipReason.NotAlong);

            var uses = GetRadialEdgeUses(id);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face)
                return Skip(DogboneSkipReason.NotTwoFaces);
            var firstUse = uses[0];
            var secondUse = uses[1];
            var first = ReadDogboneOutward(firstUse.Face, outward);
            var second = ReadDogboneOutward(secondUse.Face, outward);
            if (!first.HasValue || !second.HasValue)
                return Skip(DogboneSkipReason.NotPlanar);
            facesAtVertex ??= ReadDogboneFacesAtVertices(cancellationToken);
            var relief = DogboneReliefs.Plan(line.Start, line.End, Wall(firstUse, first.Value), Wall(secondUse, second.Value),
                options.Relief, EndFaces(edge.StartVertex!.Value), EndFaces(edge.EndVertex!.Value));
            if (relief.Cylinder is { } cylinder)
            {
                tools.Add(new(id, at, cylinder));
                return null;
            }
            return relief.Kind == DogboneReliefKind.Smooth
                ? Skip(DogboneSkipReason.Smooth) : Skip(DogboneSkipReason.Corner, relief.Kind);

            DogboneSkipReason Skip(DogboneSkipReason reason, DogboneReliefKind? corner = null)
            {
                skipped.Add(new(id, null, at, reason, corner));
                return reason;
            }

            DogboneWall Wall(BrepEdgeUseReference use, Vector3d normal)
            {
                var face = GetFace(use.Face);
                var loop = GetLoop(face.Loops[use.LoopIndex]);
                var longest = 0d;
                foreach (var loopId in face.Loops)
                    foreach (var side in GetLoop(loopId).Edges)
                    {
                        if (side.Edge == id || !TryReadDogboneLine(side.Edge, out var span))
                            continue;
                        var entry = GetEdge(side.Edge);
                        if (entry.StartVertex == edge.StartVertex || entry.StartVertex == edge.EndVertex ||
                            entry.EndVertex == edge.StartVertex || entry.EndVertex == edge.EndVertex)
                            longest = Math.Max(longest, span.End.OffsetFrom(span.Start).Length);
                    }
                var left = loop.GetTrim(use.TrimIndex).IsReversed == outward[use.Face.Index].GetValueOrDefault();
                return new(normal, left, longest);
            }

            Vector3d?[] EndFaces(BrepVertexId vertex) => facesAtVertex![vertex.Index] is { } incident
                ? incident.Where(face => face != firstUse.Face && face != secondUse.Face)
                    .Select(face => ReadDogboneOutward(face, outward)).ToArray()
                : [];
        }
    }

    /// <summary>Finds the nearest trimmed face for each model-space pick within the given distance.</summary>
    /// <param name="points">Up to 10,000 finite model-space positions.</param>
    /// <param name="reach">The finite nonnegative picking distance in model units.</param>
    /// <param name="cancellationToken">Cancels the face searches.</param>
    /// <returns>Face IDs in input order, with null for picks beyond reach. Ties follow face order.</returns>
    /// <exception cref="ArgumentException">A point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The reach or number of points is invalid.</exception>
    public BrepFaceId?[] PickDogboneFaces(ReadOnlySpan<Point3d> points, double reach,
        CancellationToken cancellationToken = default)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThan(points.Length, MaximumDogbonePicks, nameof(points));
        if (!(reach >= 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(reach));
        var picked = new BrepFaceId?[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!points[i].IsFinite)
                throw new ArgumentException("Every pick must be finite.", nameof(points));
            var best = reach;
            for (var faceIndex = 0; faceIndex < _faces.Length; faceIndex++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                BrepFaceId face = new(faceIndex);
                if (ClosestPointOnFace(face, points[i], tolerance: 0) is { } closest &&
                    closest.Distance <= best && (!picked[i].HasValue || closest.Distance < best))
                {
                    best = closest.Distance;
                    picked[i] = face;
                }
            }
        }
        return picked;
    }

    /// <summary>Subtracts the cylindrical cutters of a plan from the snapshot that produced it.</summary>
    /// <param name="plan">The plan for this body.</param>
    /// <param name="cancellationToken">Cancels cutter construction and subtraction.</param>
    /// <returns>The resulting body. An empty plan returns this snapshot.</returns>
    /// <exception cref="ArgumentException">The plan belongs to a different snapshot.</exception>
    /// <exception cref="NotSupportedException">A cutter or its Boolean difference cannot be constructed.</exception>
    public Brep ApplyDogboneReliefs(DogbonePlan plan, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(plan);
        if (!ReferenceEquals(this, plan.Source))
            throw new ArgumentException("The plan must come from this snapshot.", nameof(plan));
        cancellationToken.ThrowIfCancellationRequested();
        var result = this;
        try
        {
            foreach (var tool in plan.Tools)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var cylinder = tool.Cylinder;
                // Keep the analytic cylinder's axis canonical so axial Booleans use a stable support.
                var axis = cylinder.Axis;
                var origin = cylinder.Base;
                var dominant = Math.Abs(axis.Z) >= Math.Max(Math.Abs(axis.X), Math.Abs(axis.Y)) ? axis.Z
                    : Math.Abs(axis.Y) > Math.Abs(axis.X) ? axis.Y : axis.X;
                if (dominant < 0)
                {
                    origin = origin.Along(axis, cylinder.Height);
                    axis = axis.Scale(-1);
                }
                if (!Frame3d.TryCreateFromStep(origin, axis, default, out var frame))
                    throw new NotSupportedException("The relief cylinder has no finite frame.");
                var cutter = BrepPrimitives.CreateCylinder(frame, cylinder.Radius, cylinder.Height);
                result = Boolean(result, cutter, BrepBooleanOperation.Difference, cancellationToken: cancellationToken);
            }
            return result;
        }
        catch (NotSupportedException)
        {
            if (TryCutPrismaticDogbonePocket(plan.Tools, cancellationToken) is { } pocket)
                return pocket;
            throw;
        }
    }

    private bool TryReadDogboneLine(BrepEdgeId id, out LineSegment3d line)
    {
        var edge = GetEdge(id);
        line = default;
        if (edge.Curve is not (Line3d or LineSegment3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2 }) ||
            edge.StartVertex is not { } first || edge.EndVertex is not { } last)
            return false;
        var start = GetVertex(first).Point;
        var end = GetVertex(last).Point;
        if (start == end)
            return false;
        line = new(start, end);
        return true;
    }

    private static bool IsAlong(LineSegment3d line, Vector3d axis) =>
        line.End.OffsetFrom(line.Start).TryNormalizeDirection(out var unit) &&
        Math.Atan2(unit.Cross(axis).Length, Math.Abs(unit.Dot(axis))) <= DogboneAxisTolerance;

    private Vector3d? ReadDogboneOutward(BrepFaceId id, bool?[] outward)
    {
        if (outward[id.Index] is not { } reverse)
            return null;
        var face = GetFace(id);
        var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
        return reverse ? plane?.Normal.Scale(-1) : plane?.Normal;
    }

    private List<BrepFaceId>?[] ReadDogboneFacesAtVertices(CancellationToken cancellationToken)
    {
        var incident = new List<BrepFaceId>?[_vertices.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (vertices, _) = GetFaceBoundary(_faces[i]);
            foreach (var vertex in vertices)
                (incident[vertex.Index] ??= []).Add(new(i));
        }
        return incident;
    }

    private List<BrepEdgeId>?[] ReadDogboneEdgesAtVertices(CancellationToken cancellationToken)
    {
        var incident = new List<BrepEdgeId>?[_vertices.Length];
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge.StartVertex is { } start)
                (incident[start.Index] ??= []).Add(new(i));
            if (edge.EndVertex is { } end && end != edge.StartVertex)
                (incident[end.Index] ??= []).Add(new(i));
        }
        return incident;
    }
}
