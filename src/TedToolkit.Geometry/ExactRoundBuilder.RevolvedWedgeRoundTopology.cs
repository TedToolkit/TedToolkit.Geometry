// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Attaches the exact sector torus at the original caps of the concave wedge round.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundRevolvedWedge(Brep body, BrepEdgeRound request, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId added)
    {
        result = null;
        added = default;
        token.ThrowIfCancellationRequested();
        try
        {
            if (!TryPrepareRevolvedWedgeRound(body, request.Edge, request.Radius, tolerance, token, out var plan))
                return false;
            var guide = request.Edge;
            var old = body.GetEdge(guide);
            var wedgeRail = new BrepEdgeId(body.Edges.Length);
            var firstRib = new BrepEdgeId(body.Edges.Length + 1);
            var lastRib = new BrepEdgeId(body.Edges.Length + 2);
            var ring = new OpenRoundRail(plan.Ring.Face, plan.Ring.Loop, (id, _) =>
                id == guide ? plan.Ring.Trim : id == plan.First.Ring.Id ? plan.First.Ring.OnCone : plan.Last.Ring.OnCone);
            var wedge = new OpenRoundRail(plan.Wedge.Face, plan.Wedge.Loop, (id, _) =>
                id == wedgeRail ? plan.Wedge.Trim : id == plan.First.Wedge.Id ? plan.First.Wedge.OnCone : plan.Last.Wedge.OnCone);
            if (!TryAssembleOpenRound(body, guide, old.StartVertex!.Value, old.EndVertex!.Value, ring, wedge,
                    ReadEnd(plan.First), ReadEnd(plan.Last), plan.Patch.Surface, plan.Patch.SurfaceLabel, out var staged))
                return false;

            var edges = staged.Edges.ToArray();
            var loops = staged.Loops.ToArray();
            var faces = staged.Faces.ToArray();
            var shells = staged.Shells.ToArray();
            var regions = staged.Regions.ToArray();
            KeepClippedClock(plan.First.Wedge.Id);
            KeepClippedClock(plan.Last.Wedge.Id);

            var revised = new HashSet<BrepEdgeId>
            {
                guide, wedgeRail, firstRib, lastRib, plan.First.Ring.Id, plan.Last.Ring.Id, plan.First.Wedge.Id, plan.Last.Wedge.Id,
            };
            var radial = new BrepEdgeUseReference[]?[edges.Length];
            for (var i = 0; i < body.Edges.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var id = new BrepEdgeId(i);
                if (revised.Contains(id) || body.GetAuthoredRadialUses(i) is not { } original)
                    continue;
                radial[i] = Array.ConvertAll(original, use =>
                {
                    var before = body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                    var loop = loops[faces[use.Face.Index].Loops[use.LoopIndex].Index];
                    var slot = Enumerable.Range(0, loop.TrimCount).Single(index =>
                    {
                        var trim = loop.GetTrim(index);
                        return trim.Edge == id && trim.IsReversed == use.IsUpper && ReferenceEquals(trim.ParameterCurve, before.ParameterCurve);
                    });
                    return use with { TrimIndex = slot };
                });
            }

            var candidate = new Brep(staged.Vertices.ToArray(), edges, loops, faces, shells, regions, radial, tolerance: staged.Tolerance)
                .ReanchorAuthoredRadialUses(token);
            var roundoff = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(1024) *
                Math.Max(1, body.Vertices.ToArray().Max(vertex => vertex.Point.MaximumMagnitude))));
            if (!TryCoverTaperedWedgeRoundoff(candidate,
                    [plan.First.Corner, plan.Last.Corner, new(body.Vertices.Length), new(body.Vertices.Length + 1)], roundoff, out var vertices))
                return false;
            candidate = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: staged.Tolerance)
                .ReanchorAuthoredRadialUses(token);
            foreach (var id in revised)
                if (!HasCertifiedTwoOwnerTrims(candidate, id, tolerance, requireSameClock: true, token))
                    return false;
            if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;
            token.ThrowIfCancellationRequested();
            result = candidate;
            added = new(body.Faces.Length);
            return true;

            OpenRoundEnd ReadEnd(RevolvedWedgeRoundEnd end)
            {
                var source = body.GetFace(end.Cap);
                var extended = new BrepFace(end.CapSurface, source.Loops.ToArray(), source.FirstSideIsReversed,
                    modeledDomain: end.CapSurface.ActiveSurfaceBounds).WithTolerance(source.Tolerance);
                return new(end.Cap, end.Loop, end.Ring.Id, end.Wedge.Id, end.Rib, end.OnRound, end.OnCap,
                    new(end.Ring.Spatial, end.Ring.OnCap), new(end.Wedge.Spatial, end.Wedge.OnCap), extended);
            }

            void KeepClippedClock(BrepEdgeId id)
            {
                var source = body.GetEdge(id);
                var clipped = edges[id.Index];
                edges[id.Index] = source with { StartVertex = clipped.StartVertex, EndVertex = clipped.EndVertex, Interval = clipped.Interval };
                foreach (var use in body.GetRadialEdgeUses(id))
                {
                    var loopId = body.GetFace(use.Face).Loops[use.LoopIndex];
                    var original = body.GetLoop(loopId).GetTrim(use.TrimIndex);
                    var loop = loops[loopId.Index];
                    var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                    var index = Array.FindIndex(trims, trim => trim.Edge == id && trim.IsReversed == original.IsReversed);
                    if (index < 0)
                        throw new InvalidOperationException("The clipped curve must retain both original owners.");
                    var parameters = original.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : original.ParameterCurve;
                    trims[index] = trims[index] with { ParameterCurve = new BoundedUvCurve(parameters, clipped.Interval) };
                    loops[loopId.Index] = new(trims);
                }
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }
}
