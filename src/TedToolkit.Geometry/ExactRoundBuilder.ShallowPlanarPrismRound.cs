// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/blend.rs::a_round_too_small_to_change_the_part_is_refused.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryInsertShallowPlanarPrismRound(Brep body, BrepEdgeRound request, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId added, out BrepRoundTooSmallRefusal? refusal)
    {
        result = null;
        added = default;
        refusal = null;
        if (body is not { Faces.Length: 7, Edges.Length: 15, Vertices.Length: 10, Loops.Length: 7 } ||
            !(request.Radius > 0 && double.IsFinite(request.Radius) && tolerance > 0 && double.IsFinite(tolerance)) ||
            (uint)request.Edge.Index >= (uint)body.Edges.Length)
            return false;
        token.ThrowIfCancellationRequested();

        try
        {
            var guide = body.GetEdge(request.Edge);
            if (guide is not { Curve: LineSegment3d, Interval: { Min: 0, Max: 1 }, CurveLabel: null,
                    StartVertex: { } start, EndVertex: { } end } || start == end ||
                !TryReadTaperFaces(body, tolerance, out var faces))
                return false;
            var from = body.GetVertex(start).Point;
            var to = body.GetVertex(end).Point;
            var span = to.OffsetFrom(from);
            if (!span.TryNormalizeDirection(out var axis))
                return false;
            var sides = faces.Where(face => face.Uses.Any(use => use.Edge == request.Edge)).ToArray();
            if (sides is not [var first, var second] ||
                !TryReadPlanarRoundCap(body, faces, first, second, request.Edge, start, out var near) ||
                !TryReadPlanarRoundCap(body, faces, first, second, request.Edge, end, out var far) ||
                near.Face.Id == far.Face.Id || axis.Dot(near.Face.Inward) < 1 - AngularRoundoff ||
                -axis.Dot(far.Face.Inward) < 1 - AngularRoundoff ||
                ReadOpenRoundSide(first, second, near.FirstEnd, near.SecondEnd, from) != 1 ||
                ReadOpenRoundSide(first, second, far.FirstEnd, far.SecondEnd, to) != 1 ||
                !CanRewriteSelectedPlanarRoundEnds(body, guide, start, end, near, far))
                return false;
            var turn = Math.Atan2(first.Inward.Cross(second.Inward).Length, first.Inward.Dot(second.Inward));
            if (!(turn > Math.PI / 360 && turn < Math.PI / 18) ||
                !ProveShallowPrismSupports(body, faces, near.Face, far.Face, span, tolerance, token) ||
                !TryReadPlanarRoundResolution(body, request, requireTrimProof: true, token, out refusal, supportsProvedAffine: true) ||
                refusal.HasValue || !(request.Radius > tolerance))
                return false;

            if (!TryCompletePlanarOpenBlend(body, request.Edge, start, end, faces, first, second, near, far, axis,
                    side: 1, size: request.Radius, chamfer: false, tolerance, preserveShortenedForms: true,
                    clipAuthoredClocks: true, token, out var assembled) ||
                !RestoreShallowPrismClocks(body, assembled, request.Edge, start, end, near, far, tolerance, token, out result))
                return false;
            added = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool ProveShallowPrismSupports(Brep body, PlanarTaperFace[] faces, PlanarTaperFace near, PlanarTaperFace far,
        Vector3d span, double tolerance, CancellationToken token)
    {
        if (near.Corners.Length != 5 || far.Corners.Length != 5 || near.Corners.Distinct().Count() != 5 ||
            far.Corners.Distinct().Count() != 5 || !near.Corners.All(point => far.Corners.Contains(point.Along(span, 1))) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        var nearEdges = near.Uses.Select(use => use.Edge).ToHashSet();
        var farEdges = far.Uses.Select(use => use.Edge).ToHashSet();
        if (nearEdges.Overlaps(farEdges))
            return false;
        foreach (var face in faces)
        {
            token.ThrowIfCancellationRequested();
            if (body.GetFace(face.Id) is not { SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null,
                    DraftedSurface: null, NativeScrewProvenance: null, ScrewSweepDefinition: null } owner ||
                !HasAffineControls(owner.Surface))
                return false;
            if (face.Id != near.Id && face.Id != far.Id &&
                (face.Uses.Length != 4 || face.Corners.Distinct().Count() != 4 ||
                 face.Uses.Count(use => nearEdges.Contains(use.Edge)) != 1 || face.Uses.Count(use => farEdges.Contains(use.Edge)) != 1))
                return false;
            var anchor = new RoundedVector3d(face.Corners[0]);
            var inward = new RoundedVector3d(face.Inward);
            foreach (var vertex in body.Vertices)
                if (!face.Corners.Contains(vertex.Point) &&
                    !((new RoundedVector3d(vertex.Point) - anchor).Dot(inward).Low > tolerance))
                    return false;
        }
        for (var i = 0; i < body.Edges.Length; i++)
            if (!HasCertifiedTwoOwnerTrims(body, new(i), tolerance, requireSameClock: true, token))
                return false;
        return true;

        static bool HasAffineControls(BSplineSurface surface)
        {
            if (surface is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } ||
                surface.ControlPoints is not [var a, var b, var c, var d])
                return false;
            // The raw bilinear wall is affine when its mixed coefficient vanishes exactly.
            return SameSum(a.X, d.X, b.X, c.X) && SameSum(a.Y, d.Y, b.Y, c.Y) && SameSum(a.Z, d.Z, b.Z, c.Z);

            static bool SameSum(double a, double b, double c, double d)
            {
                var left = FloatingPointExpansion.AddWithResidual(a, b);
                return double.IsFinite(left.Sum) && left == FloatingPointExpansion.AddWithResidual(c, d);
            }
        }
    }

    private static bool RestoreShallowPrismClocks(Brep source, Brep built, BrepEdgeId guide, BrepVertexId start, BrepVertexId end,
        PlanarTaperCap near, PlanarTaperCap far, double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var edited = InnerLPrismEndEdges(near, far);
        var edges = built.Edges.ToArray();
        var loops = built.Loops.ToArray();
        var changes = new Dictionary<BrepLoopId, BrepTrim[]>();
        foreach (var id in edited)
        {
            token.ThrowIfCancellationRequested();
            var authored = source.GetEdge(id);
            var cut = edges[id.Index];
            if (cut.Interval == authored.Interval || !cut.Interval.IsContainedBy(authored.Interval))
                return false;
            edges[id.Index] = authored with { Interval = cut.Interval, StartVertex = cut.StartVertex, EndVertex = cut.EndVertex };
            var current = built.GetRadialEdgeUses(id).ToArray();
            foreach (var use in source.GetRadialEdgeUses(id))
            {
                var oldLoop = source.GetFace(use.Face).Loops[use.LoopIndex];
                var trim = source.GetLoop(oldLoop).GetTrim(use.TrimIndex);
                var owner = current.Single(next => next.Face == use.Face && next.LoopIndex == use.LoopIndex && next.IsUpper == use.IsUpper);
                var loopId = built.GetFace(owner.Face).Loops[owner.LoopIndex];
                var loop = loops[loopId.Index];
                if (!changes.TryGetValue(loopId, out var trims))
                {
                    trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                    changes.Add(loopId, trims);
                }
                trims[owner.TrimIndex] = trim with { ParameterCurve = new BoundedUvCurve(trim.ParameterCurve, cut.Interval) };
            }
        }
        foreach (var (id, trims) in changes)
            loops[id.Index] = new(trims);

        var faces = built.Faces.ToArray();
        var shells = built.Shells.ToArray();
        var regions = built.Regions.ToArray();
        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < source.Edges.Length; i++)
        {
            if (i == guide.Index || source.GetAuthoredRadialUses(i) is not { } original)
                continue;
            var current = built.GetRadialEdgeUses(new(i)).ToArray();
            radial[i] = Array.ConvertAll(original, use => current.Single(next =>
                next.Face == use.Face && next.LoopIndex == use.LoopIndex && next.IsUpper == use.IsUpper));
        }
        var candidate = new Brep(built.Vertices.ToArray(), edges, loops, faces, shells, regions, radial, tolerance: source.Tolerance);
        var scale = Math.Max(1, source.Vertices.ToArray().Max(vertex => vertex.Point.MaximumMagnitude));
        var roundoff = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(256) * scale));
        var newVertex = source.Vertices.Length;
        if (!(roundoff > 0) || !TryCoverTaperedWedgeRoundoff(candidate, [start, end, new(newVertex), new(newVertex + 1)],
                roundoff, out var covered))
            return false;
        var checkedBody = new Brep(covered, edges, loops, faces, shells, regions, radial, tolerance: source.Tolerance)
            .ReanchorAuthoredRadialUses(token);
        foreach (var id in edited)
            if (!HasCertifiedTwoOwnerTrims(checkedBody, id, tolerance, requireSameClock: true, token))
                return false;
        if (!checkedBody.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !checkedBody.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = checkedBody;
        return true;
    }
}
