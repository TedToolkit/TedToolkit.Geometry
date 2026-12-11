// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the conical window when inserting the separate circular rim round in SolidCore #19724.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryTrimRetainedConicalRingSide(Brep body, BrepFace face, RingRail original,
        BrepEdgeId seamId, BrepEdge rail, bool swapped, double target, double tolerance,
        [NotNullWhen(true)] out RingSideEdit? edit)
    {
        edit = null;
        if (swapped || face is not { SurfaceLabel: ConeFaceLabel { HalfAngleRadians: not 0 } cone,
                Plane: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null,
                ScrewSweepDefinition: null, NativeScrewProvenance: null } ||
            face.Loops is not [var outerId, var innerId] || face.NurbsForm.ActiveSurfaceBounds != face.Surface.ActiveSurfaceBounds ||
            face.NurbsForm is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 } form ||
            !form.LiesOnAnalyticSupport(new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians)))
            return false;

        var domain = form.ActiveSurfaceBounds;
        if (!HasConsumedWallClock(form.KnotsU, domain.U) ||
            !rail.Interval.HasSameBounds(domain.U) || !(domain.V.Min < target && target < domain.V.Max))
            return false;

        var oldRim = body.GetEdge(original.Use.Edge);
        var seam = body.GetEdge(seamId);
        var parameterRoundoff = CertifiedGeometry.Gamma(32) * Math.Max(1, domain.V.MaximumMagnitude);
        var outer = body.GetLoop(outerId);
        var inner = body.GetLoop(innerId);
        if (outer.TrimCount != 4 || outer.Vertex.HasValue || inner.TrimCount != 4 || inner.Vertex.HasValue ||
            oldRim.StartVertex != original.Vertex || oldRim.EndVertex != original.Vertex || oldRim.MassAttribute.HasValue ||
            body.GetVertex(original.Vertex).MassAttribute.HasValue || seam.StartVertex is not { } farVertex ||
            farVertex == original.Vertex || seam.EndVertex != original.Vertex || seam.Interval.Min != domain.V.Min ||
            Math.Abs(seam.Interval.Max - domain.V.Max) > parameterRoundoff ||
            seam.Curve is not BSplineCurve { Degree: 1, IsClamped: true, ControlPoints.Length: 2, Weights.IsEmpty: true } meridian ||
            !seam.Interval.HasSameBounds(meridian.DomainStart, meridian.DomainEnd) ||
            body.GetRadialEdgeUses(seamId) is not [var a, var b] || a.Face != original.Face || b.Face != original.Face ||
            a.LoopIndex != 0 || b.LoopIndex != 0 || a.IsUpper == b.IsUpper)
            return false;

        // The V coordinates are the authored control values. The original edge and its two
        // native pcurves agree on a separate affine clock, including its rounded last knot.
        if (!domain.V.TryInvert(target, out var fraction))
            return false;
        var cut = seam.Interval.Evaluate(fraction);
        if (!(seam.Interval.Min < cut && cut < seam.Interval.Max))
            return false;
        var span = new ParameterInterval(seam.Interval.Min, cut);
        var retained = new Bounds2d(domain.U, new ParameterInterval(domain.V.Min, target));
        var slots = new BrepTrim[outer.TrimCount];
        var trimCount = 0;
        var rimSlots = 0;
        var farSlots = 0;
        var lower = false;
        var upper = false;
        for (var i = 0; i < slots.Length; i++)
        {
            var use = slots[i] = outer.GetTrim(i);
            if (use.Edge is not { } id || !ReadLinearIso(use.ParameterCurve, out var first, out var last))
                return false;
            if (id == seamId)
            {
                if ((!Matches(a, i, use) && !Matches(b, i, use)) || (first.X != domain.U.Min && first.X != domain.U.Max) ||
                    first.X != last.X || first.Y != domain.V.Min || last.Y != domain.V.Max ||
                    !seam.Interval.HasSameBounds(use.ParameterCurve.DomainStart, use.ParameterCurve.DomainEnd) ||
                    !CurveGapQueries.TryProveSplineCorrespondence(meridian, form.CreateIsoCurveAtU(first.X).Reparameterize(seam.Interval), span,
                        tolerance, default, out var lift) || !(lift <= tolerance))
                    return false;

                lower |= first.X == domain.U.Min;
                upper |= first.X == domain.U.Max;
                trimCount++;
                slots[i] = use with { ParameterCurve = new BoundedUvCurve(use.ParameterCurve, span) };
            }
            else if (id == original.Use.Edge)
            {
                if (first != new Point2d(domain.U.Min, domain.V.Max) || last != new Point2d(domain.U.Max, domain.V.Max) ||
                    !domain.U.HasSameBounds(use.ParameterCurve.DomainStart, use.ParameterCurve.DomainEnd))
                    return false;
                rimSlots++;
                slots[i] = use with { ParameterCurve = BrepPrimitives.RingIsoTrim(
                    new(domain.U.Min, target, 0), new(domain.U.Max, target, 0), rail.Interval) };
            }
            else
            {
                var far = body.GetEdge(id);
                if (far.StartVertex != farVertex || far.EndVertex != farVertex ||
                    first != new Point2d(domain.U.Min, domain.V.Min) || last != new Point2d(domain.U.Max, domain.V.Min))
                    return false;
                farSlots++;
            }
        }
        if (trimCount != 2 || rimSlots != 1 || farSlots != 1 || !lower || !upper)
            return false;

        // The rib's inner UV loop stays on the original conical chart. An entire positive-weight
        // control hull strictly inside the retained rectangle leaves its geometry and clocks intact.
        for (var i = 0; i < inner.TrimCount; i++)
        {
            var use = inner.GetTrim(i);
            if (use.Edge is not { } id || id == seamId || id == original.Use.Edge || use.ParameterCurve is not BSplineCurve2d authored)
                return false;
            foreach (var point in authored.ControlPoints)
                if (!(retained.U.Min < point.X && point.X < retained.U.Max &&
                    retained.V.Min < point.Y && point.Y < retained.V.Max))
                    return false;
        }
        if (!body.CheckBrep(BrepValidationLevel.Full).IsValid || !body.CheckOutwardSolid().IsOutward)
            return false;

        var changed = new BrepFace(form, [outerId, innerId], face.FirstSideIsReversed, face.MassAttribute, retained, cone)
            .WithTolerance(face.Tolerance);
        var continued = (seam with { Interval = span }).WithNativeCarrier(seam.IsNativeBareLine, seam.NativeLineBasis);
        edit = new(changed, new() { [outerId] = slots }, seamId, continued);
        return true;

        static bool Matches(BrepEdgeUseReference reference, int slot, BrepTrim use) =>
            reference.TrimIndex == slot && reference.IsUpper == use.IsReversed;
    }

    private static bool ReadLinearIso(ICurve3d? parameterCurve, out Point2d first, out Point2d last)
    {
        first = last = default;
        if (parameterCurve is not BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 } linear ||
            !new ParameterInterval(linear.DomainStart, linear.DomainEnd).HasSameBounds(linear.Knots[0], linear.Knots[^1]))
            return false;
        first = linear.ControlPoints[0];
        last = linear.ControlPoints[^1];
        return first.IsFinite && last.IsFinite;
    }

    private static bool UsesRetainedConicalRingEdit(RingSideEdit edit) =>
        edit is { Face.SurfaceLabel: ConeFaceLabel, Face.Loops.Length: 2, Loops.Count: 1, Seam: not null };

    private static bool TryCompleteRetainedConicalRing(Brep source, Brep candidate, BrepEdgeId originalRim, BrepVertexId anchor,
        double tolerance, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var newVertex = new BrepVertexId(source.Vertices.Length);
        var scale = Math.Max(1, Math.Max(candidate.GetVertex(anchor).Point.MaximumMagnitude,
            candidate.GetVertex(newVertex).Point.MaximumMagnitude));
        var roundoff = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(1024) * scale));
        if (!(roundoff > 0 && double.IsFinite(roundoff)) ||
            !TryCoverTaperedWedgeRoundoff(candidate, [anchor, newVertex], roundoff, out var vertices))
            return false;

        var covered = new Brep(vertices, candidate.Edges.ToArray(), candidate.Loops.ToArray(), candidate.Faces.ToArray(),
            candidate.Shells.ToArray(), candidate.Regions.ToArray(), tolerance: candidate.Tolerance);
        foreach (var edge in new BrepEdgeId[] { originalRim, new(source.Edges.Length), new(source.Edges.Length + 1) })
            if (covered.GetRadialEdgeUses(edge) is not [var a, var b] || !HasTrim(a) || !HasTrim(b) ||
                !covered.TryBoundEdgeTrimGap(edge, tolerance, out var lift) || !(lift <= tolerance))
                return false;
        if (!covered.CheckBrep(BrepValidationLevel.Full).IsValid || !covered.CheckOutwardSolid().IsOutward)
            return false;
        result = covered;
        return true;

        bool HasTrim(BrepEdgeUseReference use) =>
            covered.GetLoop(covered.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve is not null;
    }
}
