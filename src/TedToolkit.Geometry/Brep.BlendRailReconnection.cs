// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts end_curves_follow_rail_end in blend/fillet_geom/p5.rs and the UV endpoint edit in topology/face/p2.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Installs a trimmed rail and reconnects the neighboring UV trims at its ends.</summary>
    /// <param name="rail">The open rail edge between two distinct faces.</param>
    /// <param name="blendFace">The incident blend face, identifying the chart used by the blend trim.</param>
    /// <param name="trimmed">The retained subcurve and both UV trims from the rail trim operation.</param>
    /// <param name="reconnected">The edited snapshot on success.</param>
    /// <param name="maximumGap">The positive finite model-space limit for the vertex and UV lift gaps.
    /// Null uses the body's tolerance.</param>
    /// <param name="cancellationToken">Cancels the UV lift checks.</param>
    /// <returns>True when the rail and its changed trims can be installed within the gap limit.</returns>
    /// <remarks>
    /// The original vertex positions, adjoining spatial section curves, and topology IDs are retained.
    /// Shrinking a rail can move its evaluated ends by up to the gap limit. The edge and vertex tolerances
    /// cover the new gaps. Section UV curves follow the rail with a local control point edit.
    /// Both rail trims must use the retained interval. An edited section keeps its own parameter interval.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The trimmed rail or a required curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID or the gap limit is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryReconnectTrimmedBlendRail(BrepEdgeId rail, BrepFaceId blendFace, TrimmedBlendRail trimmed,
        [NotNullWhen(true)] out Brep? reconnected, double? maximumGap = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(trimmed);
        ArgumentNullException.ThrowIfNull(trimmed.Curve);
        ArgumentNullException.ThrowIfNull(trimmed.BlendParameters);
        if ((uint)rail.Index >= (uint)_edges.Length)
            throw new ArgumentOutOfRangeException(nameof(rail));
        if ((uint)blendFace.Index >= (uint)_faces.Length)
            throw new ArgumentOutOfRangeException(nameof(blendFace));
        var limit = maximumGap ?? Tolerance;
        if (!(limit > 0 && double.IsFinite(limit)))
            throw new ArgumentOutOfRangeException(nameof(maximumGap));

        reconnected = null;
        cancellationToken.ThrowIfCancellationRequested();
        var radial = GetRadialEdgeUses(rail);
        var original = GetEdge(rail);
        var curve = trimmed.Curve;
        var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (trimmed.SupportParameters is not { } support || radial.Length != 2 || radial[0].Face == radial[1].Face ||
            original.StartVertex is not { } start || original.EndVertex is not { } end || start == end ||
            original.Interval.Min > interval.Min || original.Interval.Max < interval.Max ||
            !HasRailDomain(support) || !HasRailDomain(trimmed.BlendParameters) || !interval.IsBounded)
            return false;
        var firstIsBlend = radial[0].Face == blendFace;
        if (!firstIsBlend && radial[1].Face != blendFace)
            return false;

        var edges = (BrepEdge[])_edges.Clone();
        var loops = (BrepLoop[])_loops.Clone();
        var vertices = (BrepVertex[])_vertices.Clone();
        try
        {
            var retained = BrepCurveGeometry.ReadExactAffineSpline(original.Curve, interval);
            if (retained is null || !retained.FitsAlignedCurve(curve, limit) ||
                !CoverEndpoint(start, interval.Min, SplineKnotSide.Right) || !CoverEndpoint(end, interval.Max, SplineKnotSide.Left))
                return false;
            edges[rail.Index] = original with { Curve = curve, Interval = interval };
            if (!ReconnectLoop(radial[0], firstIsBlend ? trimmed.BlendParameters : support) ||
                !ReconnectLoop(radial[1], firstIsBlend ? support : trimmed.BlendParameters))
                return false;
            reconnected = new(vertices, edges, loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            return false;
        }

        bool HasRailDomain(BSplineCurve parameters) => parameters.DomainStart == interval.Min && parameters.DomainEnd == interval.Max;

        bool CoverEndpoint(BrepVertexId id, double t, SplineKnotSide side)
        {
            var vertex = vertices[id.Index];
            if (!vertex.Point.TryGetDistance(curve.Evaluate(t, side), out var estimate))
                return false;
            var gap = estimate.Value + estimate.ErrorBound;
            if (gap > limit)
                return false;
            vertices[id.Index] = vertex with { Tolerance = Math.Max(vertex.Tolerance, gap) };
            return true;
        }

        bool ReconnectLoop(BrepEdgeUseReference use, BSplineCurve railUv)
        {
            var face = GetFace(use.Face);
            var loopId = face.Loops[use.LoopIndex];
            var loop = GetLoop(loopId);
            var index = use.TrimIndex;
            if (loop.TrimCount < 2 || !ProveLift(face.Surface, rail, curve, railUv, interval))
                return false;
            var trims = new BrepTrim[loop.TrimCount];
            for (var i = 0; i < trims.Length; i++)
                trims[i] = loop.GetTrim(i);

            var reversed = trims[index].IsReversed;
            var previous = (index + trims.Length - 1) % trims.Length;
            var next = (index + 1) % trims.Length;
            var low = railUv.Evaluate(interval.Min, SplineKnotSide.Right);
            var high = railUv.Evaluate(interval.Max, SplineKnotSide.Left);
            if (!Move(reversed ? next : previous, start, low, atTraversalEnd: !reversed, out var movedLow) ||
                !Move(reversed ? previous : next, end, high, atTraversalEnd: reversed, out var movedHigh))
                return false;
            if (movedLow is { } first && !CheckNeighbor(first) ||
                movedHigh is { } last && last != movedLow && !CheckNeighbor(last))
                return false;
            trims[index] = trims[index] with { ParameterCurve = railUv };
            loops[loopId.Index] = new(trims, loop.Vertex);
            return true;

            bool Move(int neighbor, BrepVertexId vertex, Point3d target, bool atTraversalEnd, out int? moved)
            {
                moved = null;
                var trim = trims[neighbor];
                var editStart = atTraversalEnd == trim.IsReversed;
                var authored = trim.ParameterCurve;
                var side = editStart ? SplineKnotSide.Right : SplineKnotSide.Left;
                if (authored.Evaluate(editStart ? authored.DomainStart : authored.DomainEnd, side) == target)
                    return true;
                if (trim.Edge is not { } id || id == rail)
                    return false;
                var edge = GetEdge(id);
                if ((editStart ? edge.StartVertex : edge.EndVertex) != vertex || edge.StartVertex == edge.EndVertex ||
                    BrepCurveGeometry.ReadExactAffineSpline(authored, new(authored.DomainStart, authored.DomainEnd)) is not { } uv)
                    return false;
                var domain = new ParameterInterval(authored.DomainStart, authored.DomainEnd);
                trims[neighbor] = trim with { ParameterCurve = MoveBlendUvEnd(uv.Reparameterize(domain), target, editStart) };
                moved = neighbor;
                return true;
            }

            bool CheckNeighbor(int neighbor)
            {
                var trim = trims[neighbor];
                var id = trim.Edge!.Value;
                var other = GetEdge(id);
                var parameters = (BSplineCurve)trim.ParameterCurve;
                if (BrepCurveGeometry.ReadExactAffineSpline(other.Curve, other.Interval) is not { } model)
                    return false;
                return ProveLift(face.Surface, id, model.Reparameterize(other.Interval),
                    parameters.Reparameterize(other.Interval), other.Interval);
            }
        }

        bool ProveLift(BSplineSurface surface, BrepEdgeId id, BSplineCurve model, BSplineCurve uv, ParameterInterval domain)
        {
            if (!model.TryBoundLiftGap(uv, surface, out var proof, domain, resolution: limit / 100, sufficientBound: limit,
                    cancellationToken: cancellationToken) || proof > limit)
                return false;
            var edge = edges[id.Index];
            edges[id.Index] = edge with { Tolerance = Math.Max(edge.Tolerance, proof) };
            return true;
        }
    }

    private static BSplineCurve MoveBlendUvEnd(BSplineCurve uv, Point3d target, bool atStart)
    {
        const double reachInGaps = 20;
        var poles = uv.ControlPoints.ToArray();
        var last = poles.Length - 1;
        var first = PoleIndex(0);
        var delta = target.OffsetFrom(poles[first]);
        var gap = delta.Length;
        if (gap == 0)
            return uv;
        var run = new double[poles.Length];
        var stop = 0;
        var knots = uv.Knots;
        for (var i = 1; i <= last; i++)
        {
            var index = PoleIndex(i);
            run[i] = run[i - 1] + poles[index].OffsetFrom(poles[PoleIndex(i - 1)]).Length;
            stop = i;
            var smooth = knots[index + 1] < knots[index + uv.Degree];
            if ((i == 1 || smooth) && run[i] >= reachInGaps * gap)
                break;
        }
        var length = run[stop];
        if (!double.IsFinite(length))
            throw new ArithmeticException("The section's control polygon exceeds double precision.");
        if (length > 0)
        {
            for (var i = 1; i < stop; i++)
            {
                var index = PoleIndex(i);
                poles[index] = poles[index].Along(delta, 1 - run[i] / length);
            }
        }
        poles[first] = target;
        return new(uv.Degree, poles, knots, uv.Weights);

        int PoleIndex(int i) => atStart ? i : last - i;
    }
}
