// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmApiStitchAdvanced and the laminar sliver pass of SmStitch::DoStitching, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Independent topology policies for an advanced stitch.</summary>
/// <param name="SqueezeSmallEdges">Collapse open edges shorter than the supplied tolerance.</param>
/// <param name="SplitEdgesAtVertices">Split edges at interior points near existing vertices.</param>
/// <param name="ManifoldOnly">Limit joins to lamina and wire topology. Existing manifold edges cannot gain another face.</param>
/// <param name="RemoveLaminarSlivers">Delete isolated sheet faces whose boundary traces are degenerate or mutually covered.</param>
public sealed record BrepAdvancedStitchOptions(bool SqueezeSmallEdges = false, bool SplitEdgesAtVertices = true,
    bool ManifoldOnly = true, bool RemoveLaminarSlivers = false);

/// <summary>The output of an advanced stitch at one model-space tolerance.</summary>
/// <param name="Body">The resulting immutable B-rep snapshot.</param>
/// <param name="StitchedEdgeCount">The number of edge joins performed.</param>
/// <param name="RemainingLaminaEdgeCount">The number of edges with a single face-loop incidence after stitching.</param>
/// <param name="MaximumVertexGap">The largest separation between vertices considered coincident.</param>
/// <param name="MaximumEdgeGap">The largest measured gap between joined curved edges.</param>
public sealed record BrepAdvancedStitchResult(Brep Body, int StitchedEdgeCount, int RemainingLaminaEdgeCount,
    double MaximumVertexGap, double MaximumEdgeGap)
{
    /// <summary>Checks measured gaps using the stitched-body tolerance limits.</summary>
    /// <param name="cancellationToken">Cancels measurements and clearance proofs.</param>
    /// <returns>The tolerance gap report for the stitched snapshot.</returns>
    public BrepToleranceGapReport CheckToleranceGaps(CancellationToken cancellationToken = default) =>
        Body.CheckToleranceGaps(BrepToleranceScope.Stitched, cancellationToken);
}

public static partial class BrepStitcher
{
    /// <summary>Stitches a B-rep using independently selected cleanup and incidence policies.</summary>
    /// <param name="source">The input snapshot.</param>
    /// <param name="tolerance">The finite nonnegative model-space distance used to match geometry.</param>
    /// <param name="options">The topology policies, or null to use the defaults.</param>
    /// <returns>The resulting snapshot and stitch diagnostics.</returns>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The joined faces cannot form consistently oriented shell sides.</exception>
    public static BrepAdvancedStitchResult StitchAdvanced(Brep source, double tolerance, BrepAdvancedStitchOptions? options = null) =>
        StitchAdvanced([source], tolerance, options);

    /// <summary>Assembles B-rep snapshots and stitches them using the selected cleanup and incidence policies.</summary>
    /// <param name="sources">The input snapshots in edge-representative preference order.</param>
    /// <param name="tolerance">The finite nonnegative model-space distance used to match geometry.</param>
    /// <param name="options">The topology policies, or null to use the defaults.</param>
    /// <returns>The resulting snapshot and stitch diagnostics.</returns>
    /// <exception cref="ArgumentNullException">A source is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The joined faces cannot form consistently oriented shell sides.</exception>
    public static BrepAdvancedStitchResult StitchAdvanced(ReadOnlySpan<Brep> sources, double tolerance, BrepAdvancedStitchOptions? options = null)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        options ??= new();
        var source = Compose(sources);
        if (options.RemoveLaminarSlivers)
            source = RemoveSlivers(source, tolerance / 2);
        return new StitchState(source, solid: false, wellFormed: true, advanced: options,
            closureTracking: new(1, null, default)).RunAdvanced(tolerance);
    }

    internal static Brep SewSweepOutline(ReadOnlySpan<Brep> pieces, double tolerance,
        ReadOnlySpan<(BrepVertexId First, BrepVertexId Second)> vertexPairs = default)
    {
        var assembly = Compose(pieces);
        var options = new BrepAdvancedStitchOptions(ManifoldOnly: false);
        var state = new StitchState(assembly, solid: false, wellFormed: false, advanced: options);
        state.GlueVertexPairs(vertexPairs, tolerance);
        return state.RunAdvanced(tolerance).Body;
    }

    internal static Brep JoinShellsAtSharedVertices(Brep body, HashSet<BrepVertexId>? vertices = null) =>
        StitchState.MergeAdvancedShellContacts(body, vertices, preserveRadialUses: true);

    private static Brep RemoveSlivers(Brep source, double tolerance)
    {
        var incidences = new int[source.Edges.Length];
        foreach (var face in source.Faces)
            foreach (var id in face.Loops)
                foreach (var use in source.GetLoop(id).Edges)
                    incidences[use.Edge.Index]++;

        var keep = new bool[source.Faces.Length];
        for (var i = 0; i < keep.Length; i++)
        {
            var boundary = source.Faces[i].Loops.ToArray().SelectMany(id => source.GetLoop(id).Edges.ToArray())
                .Select(use => use.Edge).ToArray();
            keep[i] = boundary.Length == 0 || boundary.Any(id => incidences[id.Index] != 1) ||
                !IsSliver(boundary.Select(source.GetEdge).ToArray(), tolerance);
        }
        return keep.All(value => value) ? source : KeepFaces(source, keep);
    }

    private static bool IsSliver(BrepEdge[] edges, double tolerance)
    {
        if (edges.All(edge => IsStraight(edge.Curve)))
        {
            var lines = edges.Select(edge => new LineSegment3d(edge.Curve.Evaluate(edge.Interval.Min),
                edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left))).ToArray();
            for (var i = 0; i < lines.Length; i++)
            {
                if (lines[i].End.OffsetFrom(lines[i].Start).Length <= tolerance)
                    continue;
                var spans = new List<ParameterInterval>();
                for (var j = 0; j < lines.Length; j++)
                    if (i != j)
                        CoverLine(lines[i], lines[j], tolerance, spans);
                if (!Covers(new(0, 1), spans))
                    return false;
            }
            return true;
        }

        var curves = edges.Select(edge => BrepCurveGeometry.ToBoundedSpline(edge, Math.Max(tolerance / 8, 1e-12))).ToArray();
        for (var i = 0; i < curves.Length; i++)
        {
            var curve = curves[i];
            var first = curve.ControlPoints[0];
            if (curve.ControlPoints.ToArray().All(point => point.OffsetFrom(first).Length <= tolerance))
                continue;
            var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            var spans = new List<ParameterInterval>();
            for (var j = 0; j < curves.Length; j++)
                if (i != j)
                    spans.AddRange(curve.FindCoincidentSpans(curves[j], interval,
                        new(curves[j].DomainStart, curves[j].DomainEnd), tolerance)
                        .Select(overlap => overlap.FirstParameters));
            if (!Covers(interval, spans))
                return false;
        }
        return true;
    }

    private static bool IsStraight(ICurve3d curve) =>
        curve is LineSegment3d or Line3d || curve is BSplineCurve { Degree: 1 } spline && spline.ControlPoints.Length == 2;

    private static bool Covers(ParameterInterval range, List<ParameterInterval> spans)
    {
        var covered = range.Min;
        var roundoff = 1e-12 * range.Length;
        foreach (var span in spans.OrderBy(span => span.Min))
        {
            if (span.Min > covered + roundoff)
                return false;
            covered = Math.Max(covered, span.Max);
            if (covered >= range.Max - roundoff)
                return true;
        }
        return false;
    }

    private static void CoverLine(LineSegment3d first, LineSegment3d second, double tolerance, List<ParameterInterval> coverage)
    {
        var firstDirection = first.End.OffsetFrom(first.Start);
        var secondDirection = second.End.OffsetFrom(second.Start);
        var length = secondDirection.Length;
        if (!secondDirection.TryNormalizeDirection(out var unit))
        {
            CoverSection(first.Start.OffsetFrom(second.Start), firstDirection, 0, 1);
            return;
        }

        var relative = first.Start.OffsetFrom(second.Start);
        var offset = relative.Dot(unit);
        var rate = firstDirection.Dot(unit);
        var limits = new List<double> { 0, 1 };
        if (rate != 0)
        {
            var near = -offset / rate;
            var far = (length - offset) / rate;
            if (near > 0 && near < 1)
                limits.Add(near);
            if (far > 0 && far < 1)
                limits.Add(far);
        }
        limits.Sort();
        for (var i = 1; i < limits.Count; i++)
        {
            var low = limits[i - 1];
            var high = limits[i];
            var parameter = offset + rate * double.Lerp(low, high, .5);
            if (parameter <= 0)
                CoverSection(relative, firstDirection, low, high);
            else if (parameter >= length)
                CoverSection(relative.Subtract(secondDirection), firstDirection, low, high);
            else
                CoverSection(relative.Subtract(unit.Scale(offset)), firstDirection.Subtract(unit.Scale(rate)), low, high);
        }

        void CoverSection(Vector3d start, Vector3d direction, double low, double high)
        {
            if (!direction.TryNormalizeDirection(out var axis))
            {
                if (start.Length <= tolerance)
                    coverage.Add(new(low, high));
                return;
            }
            var projection = start.Dot(axis);
            var distance = start.Subtract(axis.Scale(projection)).Length;
            if (distance > tolerance)
                return;
            var radius = Math.Sqrt(tolerance - distance) * Math.Sqrt(tolerance + distance);
            var speed = direction.Length;
            low = Math.Max(low, (-projection - radius) / speed);
            high = Math.Min(high, (-projection + radius) / speed);
            if (low <= high)
                coverage.Add(new(low, high));
        }
    }

    internal static Brep KeepFaces(Brep source, bool[] keep, bool keepRadialOrder = false) =>
        KeepFaces(source, keep, out _, out _, keepRadialOrder);

    internal static Brep KeepFaces(Brep source, bool[] keep, out Dictionary<BrepEdgeId, BrepEdgeId> compactedEdges,
        out Dictionary<BrepVertexId, BrepVertexId> compactedVertices, bool keepRadialOrder = false, bool keepWires = true)
    {
        var faceIds = new BrepFaceId[keep.Length];
        var loopIds = new Dictionary<BrepLoopId, BrepLoopId>();
        var vertices = new List<BrepVertex>();
        var vertexIds = new Dictionary<BrepVertexId, BrepVertexId>();
        var edges = new List<BrepEdge>();
        var edgeIds = new Dictionary<BrepEdgeId, BrepEdgeId>();
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        for (var i = 0; i < keep.Length; i++)
        {
            if (!keep[i])
                continue;
            var face = source.Faces[i];
            faceIds[i] = new(faces.Count);
            faces.Add(face.WithLoops(face.Loops.ToArray().Select(CopyLoop).ToArray()));
        }
        var shells = new List<BrepShell>();
        var memberships = Enumerable.Range(0, source.Regions.Length).Select(_ => new List<BrepShellId>()).ToArray();
        foreach (var shell in source.Shells)
        {
            var sides = shell.Faces.ToArray().Where(use => keep[use.Face.Index])
                .Select(use => use with { Face = faceIds[use.Face.Index] }).ToArray();
            var wires = keepWires ? shell.WireEdges.ToArray().Select(CopyEdge).ToArray() : [];
            var vertex = keepWires ? CopyVertex(shell.Vertex) : null;
            if (sides.Length == 0 && wires.Length == 0 && vertex is null)
                continue;
            memberships[shell.Region.Index].Add(new(shells.Count));
            var authoredCount = sides.Length;
            if (shell.AuthoredFaces.Length != shell.Faces.Length)
            {
                authoredCount = 0;
                foreach (var use in shell.AuthoredFaces)
                    if (keep[use.Face.Index])
                        authoredCount++;
            }
            shells.Add(new(shell.Region, sides, wires, vertex, authoredCount));
        }
        var regions = source.Regions.ToArray().Select((region, i) =>
            new BrepRegion(region.IsExterior, memberships[i].ToArray(), region.IsVoid)).ToArray();
        BrepEdgeUseReference[]?[]? radial = null;
        if (keepRadialOrder)
        {
            foreach (var (before, after) in edgeIds)
                if (source.GetAuthoredRadialUses(before.Index) is { } cycle)
                {
                    radial ??= new BrepEdgeUseReference[]?[edges.Count];
                    radial[after.Index] = cycle.Where(use => keep[use.Face.Index])
                        .Select(use => use with { Face = faceIds[use.Face.Index] }).ToArray();
                }
        }
        compactedEdges = edgeIds;
        compactedVertices = vertexIds;
        return new(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells.ToArray(), regions, radial,
            tolerance: source.Tolerance);

        BrepLoopId CopyLoop(BrepLoopId id)
        {
            if (loopIds.TryGetValue(id, out var mapped))
                return mapped;
            var loop = source.GetLoop(id);
            var trims = new BrepTrim[loop.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = loop.GetTrim(i);
                trims[i] = trim.Edge is { } edge ? trim with { Edge = CopyEdge(edge) } :
                    trim with { SingularVertex = CopyVertex(trim.SingularVertex) };
            }
            loopIds.Add(id, mapped = new(loops.Count));
            loops.Add(new(trims, CopyVertex(loop.Vertex)));
            return mapped;
        }

        BrepEdgeId CopyEdge(BrepEdgeId id)
        {
            if (edgeIds.TryGetValue(id, out var mapped))
                return mapped;
            var edge = source.GetEdge(id);
            edgeIds.Add(id, mapped = new(edges.Count));
            edges.Add(edge with { StartVertex = CopyVertex(edge.StartVertex), EndVertex = CopyVertex(edge.EndVertex) });
            return mapped;
        }

        BrepVertexId? CopyVertex(BrepVertexId? id)
        {
            if (id is not { } vertex)
                return null;
            if (!vertexIds.TryGetValue(vertex, out var mapped))
            {
                vertexIds.Add(vertex, mapped = new(vertices.Count));
                vertices.Add(source.GetVertex(vertex));
            }
            return mapped;
        }
    }
}
