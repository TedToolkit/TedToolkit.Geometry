// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays blend.rs::a_round_on_a_short_rib_s_cones_reads_back_from_its_record.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundShortRibTop(Brep body, BrepEdgeRound request, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId added)
    {
        result = null;
        added = default;
        token.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (8, 15, 10, 9) ||
            !(request.Radius > tolerance && tolerance > 0 && double.IsFinite(request.Radius)) ||
            (uint)request.Edge.Index >= (uint)body.Edges.Length || !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) ||
            body.Shells.Length != 2)
            return false;
        foreach (var shell in body.Shells)
            if (shell.Faces.Length != body.Faces.Length || shell.AuthoredFaces.Length != body.Faces.Length ||
                shell.Vertex is not null || !shell.WireEdges.IsEmpty)
                return false;
        try
        {
            var id = request.Edge;
            var edge = body.GetEdge(id);
            var unit = new ParameterInterval(0, 1);
            if (edge is not { StartVertex: { } start, EndVertex: { } end, Curve: HomogeneousBSplineCurve, MassAttribute: null } ||
                start == end || body.GetVertex(start).MassAttribute is not null || body.GetVertex(end).MassAttribute is not null ||
                edge.Interval != unit || !HasCertifiedTwoOwnerTrims(body, id, tolerance, true, token) ||
                !TryReadOpenCircle(edge, tolerance / 16, out _, out var sweep) || !(sweep < Math.PI / 2) ||
                body.GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face ||
                !IsConicalSector(a) || !IsConicalSector(b) ||
                !body.TryTraceRollingBallSpine(id, request.Radius, out var spine, tolerance / 16) || spine.IsClosed ||
                !spine.TryEvaluate(.5, out var sample) || !spine.TryCreateToroidalRoundSheet(unit, tolerance, out var sheet))
                return false;
            if (a.Face != spine.FirstFace)
                (a, b) = (b, a);
            var form = sheet.Faces[0].NurbsForm;
            if (a.Face != spine.FirstFace || b.Face != spine.SecondFace || form.ActiveSurfaceBounds != new Bounds2d(unit, unit) ||
                form is not { DegreeU: 2, DegreeV: 2, ControlPointCountU: 3, ControlPointCountV: 3 } ||
                !TryReadOpenCap(body, a.Face, b.Face, id, start, out var near) ||
                !TryReadOpenCap(body, a.Face, b.Face, id, end, out var far) || near.Id == far.Id ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;
            var radius = request.Radius;
            var first = Contact(a.Face, sample.FirstParameters);
            var second = Contact(b.Face, sample.SecondParameters);
            var definition = new ExactRoundFaceLabel(ExactRoundClass.Circle, first, second, radius, sample.Center,
                tolerance, false, false, null, new(0, 1, SurfaceParameterAxis.U), ExactRoundNetKind.Revolution);
            if (!CertifyExactRoundForm(definition, form))
                return false;
            var oldEndpoints = new[] { body.GetVertex(start).Point, body.GetVertex(end).Point };
            var swept = form.GetControlNetBounds();
            var sourceArc = BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval);
            if (sourceArc is null)
                return false;
            foreach (var control in sourceArc.ControlPoints)
                swept = swept.Include(control);
            if (!ForeignFacesClear())
                return false;
            var held = new Dictionary<BrepEdgeId, ParameterInterval>();
            var trims = new Dictionary<(BrepFaceId, BrepEdgeId), BSplineCurve>();
            var railId = new BrepEdgeId(body.Edges.Length);
            var roundoff = Math.Min(tolerance / 8, CertifiedGeometry.Gamma(1024) * Math.Max(1, swept.MaximumMagnitude));
            if (!ReadEnd(near, start, 0, out var nearCut) || !ReadEnd(far, end, 1, out var farCut) ||
                !ReadRail(a, id, first.Parameters.Y, near.First, far.First, 0, out var railA) ||
                !ReadRail(b, railId, second.Parameters.Y, near.Second, far.Second, 1, out var railB) ||
                !TryAssembleOpenRound(body, id, start, end, railA, railB, nearCut, farCut, form, definition, out var staged))
                return false;

            var edges = staged.Edges.ToArray();
            var loops = staged.Loops.ToArray();
            // Restore all four original spatial and UV carriers on their smaller clocks.
            foreach (var (side, interval) in held)
            {
                var replacement = edges[side.Index];
                edges[side.Index] = body.GetEdge(side) with { StartVertex = replacement.StartVertex,
                    EndVertex = replacement.EndVertex, Interval = interval };
                foreach (var use in body.GetRadialEdgeUses(side))
                {
                    var loopId = body.GetFace(use.Face).Loops[use.LoopIndex];
                    var original = body.GetLoop(loopId).GetTrim(use.TrimIndex);
                    var loop = loops[loopId.Index];
                    var entries = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                    var slot = Array.FindIndex(entries, trim => trim.Edge == side && trim.IsReversed == original.IsReversed);
                    if (slot < 0)
                        return false;
                    entries[slot] = original with { ParameterCurve = new BoundedUvCurve(original.ParameterCurve, interval) };
                    loops[loopId.Index] = new(entries);
                }
            }
            // For two-owner edges the shell walk supplies the unique anchored cycle.
            // Preserve the original non-manifold seam's two occurrences as authored.
            var radial = new BrepEdgeUseReference[]?[edges.Length];
            for (var i = 0; i < body.Edges.Length; i++)
            {
                var original = body.GetAuthoredRadialUses(i);
                if (original is [var one, var two] && one.Face == two.Face)
                    radial[i] = original;
            }
            var candidate = Build(staged.Vertices.ToArray());
            if (!TryCoverTaperedWedgeRoundoff(candidate, [start, end, new(body.Vertices.Length), new(body.Vertices.Length + 1)],
                    roundoff, out var vertices))
                return false;
            candidate = Build(vertices);
            foreach (var changed in held.Keys.Concat([id, railId, new(railId.Index + 1), new(railId.Index + 2)]))
                if (!HasCertifiedTwoOwnerTrims(candidate, changed, tolerance, true, token))
                    return false;
            if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;
            token.ThrowIfCancellationRequested();
            result = candidate;
            added = new(body.Faces.Length);
            return true;

            Brep Build(BrepVertex[] vs) => new(vs, edges, loops, staged.Faces.ToArray(), staged.Shells.ToArray(),
                staged.Regions.ToArray(), radial, tolerance: body.Tolerance);

            bool IsConicalSector(BrepEdgeUseReference use)
            {
                var face = body.GetFace(use.Face);
                return face is { SurfaceLabel: ConeFaceLabel, ProceduralBlend: null, Loops.Length: 1 } &&
                    body.GetLoop(face.Loops[0]).TrimCount == 4 && face.Surface is
                    { DegreeU: 2, DegreeV: 1, ControlPointCountU: 3, ControlPointCountV: 2 } &&
                    face.Surface.ActiveSurfaceBounds.U == unit;
            }

            ExactRoundContact Contact(BrepFaceId face, Point2d uv)
            {
                var surface = body.GetFace(face).NurbsForm;
                var (point, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
                return new(BlendSupportKind.Cone, surface, uv, Math.CopySign(radius, sample.Center.OffsetFrom(point).Dot(du.Cross(dv))));
            }

            bool ForeignFacesClear()
            {
                for (var i = 0; i < body.Faces.Length; i++)
                {
                    token.ThrowIfCancellationRequested();
                    var f = new BrepFaceId(i);
                    if (f == a.Face || f == b.Face || f == near.Id || f == far.Id)
                        continue;
                    var surface = body.GetFace(f).NurbsForm;
                    if (swept.MinimumDistanceTo(surface.GetControlNetBounds()) > tolerance)
                        continue;
                    if (surface.RecognizeAnalyticSupport(0) is not ConeSurface3d cone || !surface.LiesOnAnalyticSupport(cone))
                        return false;
                    // A tangent plane bounds the entire positive nappe, including the stock behind its window.
                    var axis = cone.Frame.ZAxis;
                    var delta = sample.Center.OffsetFrom(cone.Frame.Origin);
                    if (!delta.Subtract(axis.Scale(delta.Dot(axis))).TryNormalizeDirection(out var normal))
                        return false;
                    var direction = normal.Subtract(axis.Scale(cone.Slope));
                    var clearance = 2 * tolerance * direction.Length;
                    foreach (var p in form.ControlPoints)
                        if (!(p.OffsetFrom(cone.Frame.Origin).Dot(direction) - cone.RadiusAtOrigin > clearance))
                            return false;
                    foreach (var p in sourceArc.ControlPoints)
                        if (!(p.OffsetFrom(cone.Frame.Origin).Dot(direction) - cone.RadiusAtOrigin > clearance))
                            return false;
                }
                return true;
            }

            bool ReadEnd(OpenCapSite site, BrepVertexId corner, int u, [NotNullWhen(true)] out OpenRoundEnd? endCut)
            {
                endCut = null;
                var face = body.GetFace(site.Id);
                if (!AffineSurfaceChart.TryCreate(face.NurbsForm, out var chart))
                    return false;
                var cut = form.CreateIsoCurveAtU(u);
                var projected = new BSplineCurve(cut.Degree, Array.ConvertAll(cut.ControlPoints.ToArray(), p =>
                {
                    var uv = chart.ParametersOf(p);
                    return new Point3d(uv.X, uv.Y, 0);
                }), cut.Knots, cut.Weights);
                var across = new LineSegment3d(new(u, 0, 0), new(u, 1, 0)).ToBSplineCurve();
                var box = new Bounds3d(oldEndpoints[u]);
                foreach (var p in cut.ControlPoints)
                    box = box.Include(p);
                var rim = body.GetLoop(site.Loop);
                for (var slot = 0; slot < rim.TrimCount; slot++)
                {
                    var trim = rim.GetTrim(slot);
                    if (trim.Edge is not { } boundary)
                        return false;
                    if (boundary == site.First || boundary == site.Second)
                        continue;
                    var original = body.GetEdge(boundary);
                    if (BrepCurveGeometry.ReadExactAffineSpline(original.Curve, original.Interval) is not { } curve)
                        return false;
                    var bounds = Bounds3d.Empty;
                    foreach (var p in curve.ControlPoints)
                        bounds = bounds.Include(p);
                    if (!(box.MinimumDistanceTo(bounds) > tolerance))
                        return false;
                }
                var middle = projected.Evaluate(.5);
                if (body.ClassifyFaceUv(site.Id, new(middle.X, middle.Y), tolerance).Location != BrepFacePointLocation.Interior ||
                    !Prove(cut, projected, face.NurbsForm, unit) || !Prove(cut, across, form, unit) ||
                    !ReadSide(site.First, a.Face, site.Id, corner, cut.ControlPoints[0], out var x) ||
                    !ReadSide(site.Second, b.Face, site.Id, corner, cut.ControlPoints[^1], out var y))
                    return false;
                endCut = new(site.Id, site.Loop, site.First, site.Second, cut, across, projected, x, y);
                return true;
            }

            bool ReadSide(BrepEdgeId side, BrepFaceId cone, BrepFaceId cap, BrepVertexId vertex, Point3d point, out OpenRoundShortening shortening)
            {
                shortening = default;
                var old = body.GetEdge(side);
                if (old.MassAttribute is not null || !HasCertifiedTwoOwnerTrims(body, side, tolerance, true, token) ||
                    ReadLine(old.Curve, old.Interval) is not { } carrier ||
                    old.Curve.SolvePoint(point, new(CurvePointQuery.Intersect, roundoff), old.Interval) is not
                    [{ IsRange: false, Parameters.Min: var t, Distance: var miss }] ||
                    !(miss <= roundoff && t > old.Interval.Min && t < old.Interval.Max))
                    return false;
                var range = old.StartVertex == vertex ? new(t, old.Interval.Max) : new ParameterInterval(old.Interval.Min, t);
                if (old.StartVertex != vertex && old.EndVertex != vertex || !held.TryAdd(side, range))
                    return false;
                foreach (var owner in new[] { cone, cap })
                {
                    if (ReadAffine(body, side, owner, old.Interval) is not { } uv ||
                        !Prove(carrier, uv, body.GetFace(owner).NurbsForm, range))
                        return false;
                    trims.Add((owner, side), uv.Extract(range));
                }
                shortening = new(carrier.Extract(range), trims[(cap, side)]);
                return true;
            }

            bool ReadRail(BrepEdgeUseReference use, BrepEdgeId newId, double v, BrepEdgeId lo, BrepEdgeId hi,
                int bandV, [NotNullWhen(true)] out OpenRoundRail? rail)
            {
                rail = null;
                var owner = body.GetFace(use.Face);
                var loopId = owner.Loops[use.LoopIndex];
                var boundary = body.GetLoop(loopId);
                if (boundary.GetTrim(use.TrimIndex).ParameterCurve is not { } original ||
                    ReadRetimedLine(original, unit) is not { } oldMap)
                    return false;
                var p = oldMap.ControlPoints[0];
                var q = oldMap.ControlPoints[^1];
                if (p.X != 0 || q.X != 1 || p.Y != q.Y || !(v > owner.NurbsForm.DomainV.Start && v < owner.NurbsForm.DomainV.End))
                    return false;
                var uv = new LineSegment3d(new(0, v, 0), new(1, v, 0)).ToBSplineCurve();
                var isocurve = form.CreateIsoCurveAtV(bandV);
                if (!Prove(isocurve, uv, owner.NurbsForm, unit) ||
                    body.ClassifyFaceUv(use.Face, new(.5, v), tolerance).Location != BrepFacePointLocation.Interior)
                    return false;
                var strip = new ParameterInterval(p.Y, v);
                for (var slot = 0; slot < boundary.TrimCount; slot++)
                {
                    if (slot == use.TrimIndex)
                        continue;
                    var trim = boundary.GetTrim(slot);
                    if (trim.Edge is not { } side)
                        return false;
                    if (side == lo || side == hi)
                    {
                        var end = trims[(use.Face, side)];
                        var expected = side == lo ? 0 : 1;
                        if (end.ControlPoints.ToArray().Any(point => point.X != expected))
                            return false;
                        continue;
                    }
                    if (BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, body.GetEdge(side).Interval) is not { } other)
                        return false;
                    var range = ParameterInterval.Empty;
                    foreach (var c in other.ControlPoints)
                        range = range.Include(c.Y);
                    if (!(range.Max + OpenChartRoundoff(strip) < strip.Min || strip.Max + OpenChartRoundoff(strip) < range.Min))
                        return false;
                }
                rail = new(use.Face, loopId, (chosen, _) => chosen == newId ? uv : trims[(use.Face, chosen)]);
                return true;
            }

            bool Prove(BSplineCurve model, BSplineCurve uv, BSplineSurface owner, ParameterInterval clock) =>
                CurveGapQueries.TryBoundLiftGapInDomain(model, uv, owner, owner.ActiveSurfaceBounds, clock, tolerance, token,
                    out var gap, allowPolynomialTaylor: true, usePolynomialPieces: true) && gap <= tolerance;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }
}
