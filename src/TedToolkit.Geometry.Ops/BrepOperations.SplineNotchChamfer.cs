// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the named-side short-seam chamfer in solidcore-ops/src/blend.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Chamfers a circular notch in a spline rim or the seven edges of a notch through its round.</summary>
    /// <param name="body">The source solid. Its record remains unchanged.</param>
    /// <param name="requests">The two spline rim pieces and the middle piece of the three-piece notch, or all five rim pieces.
    /// For these picks, name the common cap first. A notch through a round requires its back and both three-part
    /// chains, with the cap, round and outside wall first. Use the same two setbacks for every request.</param>
    /// <param name="chamfered">The validated portable solid on success, or <see langword="null"/> on refusal.</param>
    /// <param name="chamferFaces">The exterior and notch bevels, or the seven bevels by source edge ID. Empty on refusal.</param>
    /// <param name="tolerance">The finite positive model-space distance for certifying the new boundary.</param>
    /// <param name="cancellationToken">Cancels seam placement, construction, or validation.</param>
    /// <returns>True when the complete rim chamfer fits and both mitres close.</returns>
    /// <exception cref="ArgumentNullException">The source or a request's size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A pick, first support or the tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The source record is invalid or an edge is selected more than once.</exception>
    /// <exception cref="NotSupportedException">The source record cannot be decoded.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryChamferSplineNotchRim(BrepRecord body, ReadOnlySpan<BrepChamferRequest> requests,
        [NotNullWhen(true)] out BrepRecord? chamfered, out ImmutableArray<BrepFaceId> chamferFaces,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        chamfered = null;
        chamferFaces = [];
        BrepConverter.ValidateRecord(body);
        var distinct = new HashSet<BrepEdgeId>();
        foreach (var request in requests)
        {
            if ((uint)request.Edge.Index >= (uint)body.Edges.Length || (uint)request.FirstSupport.Index >= (uint)body.Faces.Length)
                throw new ArgumentOutOfRangeException(nameof(requests));
            ArgumentNullException.ThrowIfNull(request.Size);
            if (!distinct.Add(request.Edge))
                throw new ArgumentException("Each edge may be chosen only once.", nameof(requests));
        }
        if (requests.Length is not (3 or 5 or 7))
            return false;

        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (requests.Length == 7)
            return TryPublishRoundedNotch(source, requests, tolerance, cancellationToken, out chamfered, out chamferFaces);
        if (PrepareSelectedSplineNotchChamfer(source, requests, tolerance, cancellationToken) is not { } plan ||
            !plan.Guide.Body.TryAssembleUprightChamferNotch(plan.Guide, plan.CapSetback, plan.WallSetback, tolerance,
                out var candidate, out var faces, cancellationToken) || faces is not [var exterior, var notch] || exterior == notch ||
            WritePerimeterChamfer(candidate, cancellationToken) is not { } portable)
            return false;

        cancellationToken.ThrowIfCancellationRequested();
        chamfered = portable;
        chamferFaces = [.. faces];
        return true;
    }

    /// <summary>Chamfers a notch that crosses the top round of a spline extrusion.</summary>
    /// <param name="body">The source solid, unchanged on success or refusal.</param>
    /// <param name="edges">The back edge and both tangent chains of three edges, in any order.</param>
    /// <param name="facing">The nonzero direction toward the top face. A tied side follows its tangent chain.</param>
    /// <param name="size">The first setback on the exterior and the second on the notch walls.</param>
    /// <param name="chamfered">The validated solid or <see langword="null"/> on refusal.</param>
    /// <param name="chamferFaces">The seven bevels by source edge ID, or an empty array on refusal.</param>
    /// <param name="tolerance">A positive finite construction tolerance in model units.</param>
    /// <param name="cancellationToken">Cancels side selection and construction.</param>
    /// <returns>True when both chains and their mitres fit.</returns>
    /// <exception cref="ArgumentNullException">The source or size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The direction, a pick or the tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The source is invalid or a pick is repeated.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryChamferSplineNotchRimFacing(BrepRecord body, ReadOnlySpan<BrepEdgeId> edges,
        Vector3d facing, ChamferSize size, [NotNullWhen(true)] out BrepRecord? chamfered,
        out ImmutableArray<BrepFaceId> chamferFaces, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(size);
        cancellationToken.ThrowIfCancellationRequested();
        if (!facing.TryGetLengthAndDirection(out _, out var direction))
            throw new ArgumentOutOfRangeException(nameof(facing));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        chamfered = null;
        chamferFaces = [];
        var distinct = new HashSet<BrepEdgeId>();
        foreach (var id in edges)
        {
            if ((uint)id.Index >= (uint)body.Edges.Length)
                throw new ArgumentOutOfRangeException(nameof(edges));
            if (!distinct.Add(id))
                throw new ArgumentException("Each edge may be chosen only once.", nameof(edges));
        }
        if (edges.Length != 7)
            return false;
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var requests = new List<BrepChamferRequest>();
        var tied = new List<(BrepEdgeId Edge, BrepChamferSupports Supports)>();
        // solidcore-ops/src/blend.rs::chamfer_sides_facing. An upright edge
        // inherits the common notch wall from the adjacent quarter round.
        foreach (var id in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!source.TryGetChamferSupports(id, out var supports))
                return false;
            var lean = supports.FirstOutwardNormal.Dot(direction) - supports.SecondOutwardNormal.Dot(direction);
            if (Math.Abs(lean) <= 1e-12)
                tied.Add((id, supports));
            else
                requests.Add(new(id, lean > 0 ? supports.First : supports.Second, size));
        }
        foreach (var (id, supports) in tied)
        {
            var edge = source.GetEdge(id);
            BrepFaceId? first = null;
            foreach (var request in requests)
            {
                var neighbor = source.GetEdge(request.Edge);
                if (edge.StartVertex != neighbor.StartVertex && edge.EndVertex != neighbor.StartVertex &&
                    edge.StartVertex != neighbor.EndVertex && edge.EndVertex != neighbor.EndVertex)
                    continue;
                var uses = source.GetRadialEdgeUses(request.Edge);
                var other = uses[0].Face == request.FirstSupport ? uses[1].Face : uses[0].Face;
                if (other == supports.First || other == supports.Second)
                {
                    var selected = other == supports.First ? supports.Second : supports.First;
                    if (first.HasValue && first != selected)
                        return false;
                    first = selected;
                }
            }
            if (!first.HasValue)
                return false;
            requests.Add(new(id, first.Value, size));
        }
        return TryPublishRoundedNotch(source, requests.ToArray(), tolerance, cancellationToken, out chamfered, out chamferFaces);
    }

    private static bool TryPublishRoundedNotch(Brep source, ReadOnlySpan<BrepChamferRequest> requests, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out BrepRecord? chamfered, out ImmutableArray<BrepFaceId> chamferFaces)
    {
        chamfered = null;
        chamferFaces = [];
        if (source.ChamferRoundedNotch(requests, tolerance, cancellationToken) is not { } solid ||
            WritePerimeterChamfer(solid, cancellationToken) is not { } result)
            return false;
        chamfered = result;
        chamferFaces = [.. Enumerable.Range(source.Faces.Length, requests.Length).Select(i => new BrepFaceId(i))];
        return true;
    }

    internal sealed record SelectedSplineNotchChamfer(Brep.PreparedChamferNotchGuide Guide, double CapSetback, double WallSetback);

    private readonly record struct SplineChamferRimUse(BrepEdgeId Id, BrepVertexId Start, BrepVertexId End, BrepFaceId Wall,
        bool Reversed, ParameterInterval Clock);

    private sealed record SplineChamferRim(SplineChamferRimUse[] Exterior, SplineChamferRimUse[] Notch,
        BrepEdgeId FirstRuling, BrepEdgeId LastRuling);

    internal static SelectedSplineNotchChamfer? PrepareSelectedSplineNotchChamfer(Brep source,
        ReadOnlySpan<BrepChamferRequest> requests, double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (requests.Length is not (3 or 5) || !source.IsManifoldSolid || source.GetMaterialCensus() != (1, 0) ||
            !(tolerance > 0 && double.IsFinite(tolerance)) || requests[0].Size is not { } size ||
            size.MeasureAt(Math.PI / 2) is not SetbackChamfer dimensions ||
            !(dimensions.FirstDistance > 32 * tolerance && dimensions.SecondDistance > 32 * tolerance))
            return null;
        var cap = requests[0].FirstSupport;
        var picked = new HashSet<BrepEdgeId>();
        foreach (var request in requests)
        {
            if (request.FirstSupport != cap || request.Size != size || (uint)request.Edge.Index >= (uint)source.Edges.Length ||
                !picked.Add(request.Edge))
                return null;
        }
        if ((uint)cap.Index >= (uint)source.Faces.Length)
            return null;

        try
        {
            if (ReadSplineChamferRim(source, cap, exteriorCount: 2) is not { } raw ||
                !picked.Contains(raw.Exterior[0].Id) || !picked.Contains(raw.Exterior[1].Id) || !picked.Contains(raw.Notch[1].Id) ||
                picked.Count == 5 && (!picked.Contains(raw.Notch[0].Id) || !picked.Contains(raw.Notch[2].Id)) ||
                !HasSplineChamferShortSeam(source, raw.Exterior, Math.Max(dimensions.FirstDistance, dimensions.SecondDistance), cancellationToken))
                return null;
            var exteriorWall = raw.Exterior[0].Wall;
            var notchWall = raw.Notch[0].Wall;
            if (!source.TryPlanSplineSeamInGap(exteriorWall, [raw.Exterior[0].Id, raw.Exterior[1].Id], SurfaceParameterAxis.U,
                    out var placement, cancellationToken) ||
                !source.TryMovePeriodicBandSeam(exteriorWall, placement.Gap.Midpoint, out var moved, cancellationToken) ||
                moved.Faces.Length != source.Faces.Length ||
                !ReferenceEquals(source.GetFace(cap).Plane, moved.GetFace(cap).Plane) ||
                !ReferenceEquals(source.GetFace(notchWall).NurbsForm, moved.GetFace(notchWall).NurbsForm) ||
                ReadSplineChamferRim(moved, cap, exteriorCount: 1) is not { } current ||
                current.Exterior[0].Wall != exteriorWall || current.Notch[0].Wall != notchWall ||
                current.Exterior[0].Reversed != raw.Exterior[0].Reversed ||
                !Retains(raw.FirstRuling, current.FirstRuling) || !Retains(raw.LastRuling, current.LastRuling))
                return null;
            for (var i = 0; i < raw.Notch.Length; i++)
                if (!Retains(raw.Notch[i].Id, current.Notch[i].Id) || raw.Notch[i].Reversed != current.Notch[i].Reversed)
                    return null;

            var joined = moved.GetEdge(current.Exterior[0].Id);
            foreach (var piece in raw.Exterior)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = source.GetEdge(piece.Id);
                var point = edge.Curve.Evaluate(edge.Interval.Midpoint);
                if (BrepCurveGeometry.SolvePoint(joined, point, new(CurvePointQuery.Intersect, source.Tolerance, SingleResult: true))
                    is not [{ Parameters.Min: var parameter }] || !(joined.Interval.Min < parameter && parameter < joined.Interval.Max))
                    return null;
            }
            var notchIds = Array.ConvertAll(current.Notch, static use => use.Id);
            return moved.TryPrepareChamferNotchGuide(current.Exterior[0].Id, cap, notchIds, tolerance, out var prepared, cancellationToken)
                ? new(prepared, dimensions.FirstDistance, dimensions.SecondDistance) : null;

            bool Retains(BrepEdgeId before, BrepEdgeId after) =>
                source.GetEdge(before) is { StartVertex: { } start, EndVertex: { } end } prior &&
                moved.GetEdge(after) is { StartVertex: { } startAfter, EndVertex: { } endAfter } held &&
                ReferenceEquals(prior.Curve, held.Curve) && prior.Interval == held.Interval && prior.Tolerance == held.Tolerance &&
                Equals(prior.CurveLabel, held.CurveLabel) && prior.MassAttribute == held.MassAttribute &&
                UnchangedVertex(start, startAfter) && UnchangedVertex(end, endAfter);

            bool UnchangedVertex(BrepVertexId before, BrepVertexId after)
            {
                var prior = source.GetVertex(before);
                var held = moved.GetVertex(after);
                return prior.Point == held.Point && prior.Tolerance == held.Tolerance && prior.MassAttribute == held.MassAttribute;
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static SplineChamferRim? ReadSplineChamferRim(Brep body, BrepFaceId cap, int exteriorCount)
    {
        const int notchCount = 3;
        if (body.GetFace(cap) is not { Plane: not null, Loops: [var outer], ProceduralBlend: null, ProceduralSweep: null })
            return null;
        var loop = body.GetLoop(outer);
        if (loop.Vertex.HasValue || loop.TrimCount != exteriorCount + notchCount)
            return null;
        var exterior = new List<SplineChamferRimUse>(exteriorCount);
        var notch = new List<SplineChamferRimUse>(notchCount);
        var distinct = new HashSet<BrepEdgeId>();
        BrepVertexId? first = null;
        BrepVertexId? previous = null;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id || !distinct.Add(id) || GetSplineChamferOtherOwner(body, id, cap) is not { } wall ||
                body.GetEdge(id) is not { StartVertex: { } start, EndVertex: { } end, MassAttribute: null } edge || start == end ||
                !(edge.Interval.Length > 0) || !edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                return null;
            var entry = new SplineChamferRimUse(id, start, end, wall, trim.IsReversed, edge.Interval);
            var tail = trim.IsReversed ? end : start;
            if (previous.HasValue && previous != tail)
                return null;
            first ??= tail;
            previous = trim.IsReversed ? start : end;
            switch (body.GetFace(wall))
            {
                case { Plane: null, SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                    NurbsForm: { DegreeU: 3, DegreeV: 1, ControlPointCountV: 2 } }
                    when edge.Curve is BSplineCurve { Degree: 3, Weights.IsEmpty: true }:
                    exterior.Add(entry);
                    break;
                case { Plane: null, SurfaceLabel: CylinderFaceLabel, ProceduralBlend: null, ProceduralSweep: null }
                    when edge is { Curve: BSplineCurve, CurveLabel: Circle3d }:
                    notch.Add(entry);
                    break;
                default:
                    return null;
            }
        }
        if (previous != first || exterior.Count != exteriorCount || notch.Count != notchCount ||
            exterior.Any(use => use.Wall != exterior[0].Wall || use.Reversed != exterior[0].Reversed) ||
            notch.Any(use => use.Wall != notch[0].Wall || use.Reversed == exterior[0].Reversed))
            return null;
        if (exteriorCount == 2 && exterior[1].End == exterior[0].Start)
            (exterior[0], exterior[1]) = (exterior[1], exterior[0]);
        if (exteriorCount == 2 && exterior[0].End != exterior[1].Start)
            return null;

        var ordered = new SplineChamferRimUse[notchCount];
        var at = exterior[0].Start;
        for (var i = 0; i < ordered.Length; i++)
        {
            var next = notch.FindIndex(use => use.Start == at);
            if (next < 0 || notch.Count(use => use.Start == at) != 1 ||
                i > 0 && (ordered[i - 1].Clock.Max != notch[next].Clock.Min || Incident(body, at).Length != 2 ||
                    body.GetVertex(at).MassAttribute.HasValue))
                return null;
            ordered[i] = notch[next];
            at = notch[next].End;
            notch.RemoveAt(next);
        }
        if (at != exterior[^1].End || GetRuling(exterior[0].Start, exterior[0], ordered[0]) is not { } firstRuling ||
            GetRuling(exterior[^1].End, exterior[^1], ordered[^1]) is not { } lastRuling || firstRuling == lastRuling)
            return null;
        return new([.. exterior], ordered, firstRuling, lastRuling);

        BrepEdgeId? GetRuling(BrepVertexId mouth, SplineChamferRimUse outerUse, SplineChamferRimUse notchUse)
        {
            var incidence = Incident(body, mouth);
            var others = incidence.Where(id => id != outerUse.Id && id != notchUse.Id).ToArray();
            return incidence.Length == 3 && others is [var ruling] && GetSplineChamferOtherOwner(body, ruling, outerUse.Wall) == notchUse.Wall
                ? ruling : null;
        }
    }

    private static bool HasSplineChamferShortSeam(Brep body, SplineChamferRimUse[] exterior, double reach,
        CancellationToken cancellationToken)
    {
        var joint = exterior[0].End;
        var wall = exterior[0].Wall;
        var incident = Incident(body, joint);
        var remaining = incident.Where(id => id != exterior[0].Id && id != exterior[1].Id).ToArray();
        if (incident.Length != 3 || remaining is not [var seam] || body.GetVertex(joint).MassAttribute.HasValue ||
            body.GetRadialEdgeUses(seam) is not [var a, var b] || a.Face != wall || b.Face != wall || a.IsUpper == b.IsUpper ||
            !body.TryGetEdgeTurn(exterior[0].Id, exterior[1].Id, joint, out var turn) || turn > 1e-6)
            return false;
        return ShortEnough(exterior[0]) || ShortEnough(exterior[1]);

        bool ShortEnough(SplineChamferRimUse pick) => body.GetEdge(pick.Id).Curve.TryProveLengthAtMost(pick.Clock, reach,
            out var shortEnough, 256, cancellationToken) && shortEnough;
    }

    private static BrepFaceId? GetSplineChamferOtherOwner(Brep body, BrepEdgeId edge, BrepFaceId given) =>
        body.GetRadialEdgeUses(edge) is [var a, var b] && a.Face != b.Face ?
            a.Face == given ? b.Face : b.Face == given ? a.Face : null : null;

    private static BrepEdgeId[] Incident(Brep body, BrepVertexId vertex)
    {
        var result = new List<BrepEdgeId>(3);
        for (var i = 0; i < body.Edges.Length; i++)
            if (body.Edges[i].StartVertex == vertex || body.Edges[i].EndVertex == vertex)
                result.Add(new(i));
        return [.. result];
    }
}
