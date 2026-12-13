// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the authored cylinder window needed by the closed boss rail in SolidCore #23835.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record RetainedCylinderRingTrim(BrepFace Face, BrepLoopId Loop, BrepTrim[] Trims,
        BrepEdgeId Seam, BrepEdge ContinuedSeam);

    internal static bool TryPrepareRetainedCylinderRingTrim(Brep body, BrepFaceId owner, BrepEdgeId rim,
        BrepEdgeId seamId, BrepEdge rail, bool swapped, double target, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out RetainedCylinderRingTrim? prepared)
    {
        prepared = null;
        token.ThrowIfCancellationRequested();
        var face = body.GetFace(owner);
        if (face is not { SurfaceLabel: CylinderFaceLabel cylinder, Plane: null, ModeledDomain: null,
                ProceduralBlend: null, ProceduralSweep: null, ScrewSweepDefinition: null, DraftedSurface: null,
                NativeScrewProvenance: null, Loops.Length: 1 } ||
            !face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
            return false;
        var surface = swapped ? face.Surface.SwapUV() : face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        if (surface is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 } ||
            !HasConsumedWallClock(surface.KnotsU, domain.U))
            return false;

        var loopId = face.Loops[0];
        var loop = body.GetLoop(loopId);
        var ring = body.GetEdge(rim);
        if (loop.TrimCount != 4 || ring.MassAttribute.HasValue ||
            ring.StartVertex is not { } nearVertex || ring.EndVertex != nearVertex ||
            body.GetVertex(nearVertex).MassAttribute.HasValue ||
            body.GetEdge(seamId) is not { Curve: LineSegment3d meridian, StartVertex: { } from, EndVertex: { } to } seam ||
            (from == nearVertex) == (to == nearVertex) || body.GetRadialEdgeUses(seamId) is not [var left, var right] ||
            left.Face != owner || right.Face != owner || left.IsUpper == right.IsUpper)
            return false;

        var farVertex = from == nearVertex ? to : from;
        var slots = new BrepTrim[4];
        var nearSlot = -1;
        var farSlot = -1;
        var lowerSeam = -1;
        var upperSeam = -1;
        Point3d nearStart = default;
        Point3d nearEnd = default;
        Point3d farStart = default;
        var axialSpan = surface.Evaluate(domain.U.Min, domain.V.Max).OffsetFrom(surface.Evaluate(domain.U.Min, domain.V.Min)).Length;
        if (!(axialSpan > 0)) return false;
        // The axial map of this certified ruled cylinder is affine. The Boolean's degree-elevated
        // rim can carry roundoff in a nominally constant UV ordinate.
        var axialRoundoff = Math.Min(CertifiedGeometry.Gamma(8) * domain.V.MaximumMagnitude,
            (tolerance / 16) * (domain.V.Length / axialSpan));
        for (var i = 0; i < slots.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var use = slots[i] = loop.GetTrim(i);
            if (use.Edge is not { } edgeId || use.ParameterCurve is not { } uv ||
                !ReadRetainedRingIsoEnds(uv, body.GetEdge(edgeId).Interval, swapped, edgeId == rim, axialRoundoff, out var a, out var b))
                return false;

            if (edgeId == seamId)
            {
                if (a.X == domain.U.Min && b.X == a.X && lowerSeam < 0)
                    lowerSeam = i;
                else if (a.X == domain.U.Max && b.X == a.X && upperSeam < 0)
                    upperSeam = i;
                else
                    return false;
            }
            else
            {
                if (!domain.U.HasSameBounds(Math.Min(a.X, b.X), Math.Max(a.X, b.X)) || a.Y != b.Y)
                    return false;
                if (edgeId == rim && nearSlot < 0)
                {
                    nearSlot = i;
                    nearStart = a;
                    nearEnd = b;
                }
                else if (farSlot < 0 && body.GetEdge(edgeId) is { StartVertex: var start, EndVertex: var end } &&
                    start == farVertex && end == farVertex)
                {
                    farSlot = i;
                    farStart = a;
                }
                else
                    return false;
            }
        }

        if (nearSlot < 0 || farSlot < 0 || lowerSeam < 0 || upperSeam < 0 ||
            !MatchesSeamUse(left) || !MatchesSeamUse(right) ||
            !(domain.V.Min < nearStart.Y && nearStart.Y < domain.V.Max) ||
            (farStart.Y != domain.V.Min && farStart.Y != domain.V.Max) ||
            !StrictlyBetween(target, nearStart.Y, farStart.Y) ||
            !HasCertifiedTwoOwnerTrims(body, rim, tolerance, requireSameClock: true, token) ||
            !body.TryBoundEdgeTrimGap(seamId, tolerance, out var seamLift, token) || !(seamLift <= tolerance) ||
            !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
            return false;

        var seamNear = from == nearVertex ? seam.Interval.Min : seam.Interval.Max;
        var seamFar = from == nearVertex ? seam.Interval.Max : seam.Interval.Min;
        foreach (var slot in new[] { lowerSeam, upperSeam })
        {
            var original = slots[slot].ParameterCurve;
            if (Across(original.Evaluate(seamNear)) != nearStart.Y || Across(original.Evaluate(seamFar)) != farStart.Y)
                return false;
        }

        var railPoint = rail.Curve.Evaluate(rail.Interval.Min, SplineKnotSide.Right);
        var hit = meridian.ClosestPointTo(railPoint);
        var scale = Math.Max(1, face.Surface.GetControlNetBounds().Size.Length);
        var roundoff = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(1024) * scale));
        if (!(roundoff > 0 && double.IsFinite(roundoff)) ||
            !StrictlyBetween(hit.Parameter, seamNear, seamFar) ||
            !CurveGapQueries.TryBoundPointDistance(meridian.Evaluate(hit.Parameter), railPoint, out var gap) || gap > roundoff)
            return false;
        var axial = Across(slots[lowerSeam].ParameterCurve.Evaluate(hit.Parameter));
        var otherAxial = Across(slots[upperSeam].ParameterCurve.Evaluate(hit.Parameter));
        var firstTip = face.Surface.Evaluate(swapped ? axial : domain.U.Min, swapped ? domain.U.Min : axial);
        var lastTip = face.Surface.Evaluate(swapped ? otherAxial : domain.U.Max, swapped ? domain.U.Max : otherAxial);
        var givenTip = face.Surface.Evaluate(swapped ? target : domain.U.Min, swapped ? domain.U.Min : target);
        if (axial != otherAxial || !StrictlyBetween(axial, nearStart.Y, farStart.Y) ||
            !CurveGapQueries.TryBoundPointDistance(firstTip, railPoint, out var firstGap) || firstGap > roundoff ||
            !CurveGapQueries.TryBoundPointDistance(lastTip, railPoint, out var lastGap) || lastGap > roundoff ||
            !CurveGapQueries.TryBoundPointDistance(givenTip, railPoint, out var givenGap) || givenGap > roundoff)
            return false;

        var interval = new ParameterInterval(hit.Parameter, seamFar);
        var clip = new Bounds2d(domain.U, new(axial, farStart.Y));
        var modeled = swapped ? clip.Transpose() : clip;
        var railTrim = BrepPrimitives.RingIsoTrim(RingParameters(nearStart.X, axial, swapped),
            RingParameters(nearEnd.X, axial, swapped), rail.Interval);
        // The two original affine seam trims stay on the same sides of the cylinder chart.
        // The exact subinterval from the proved cut to the held rim keeps both original lifts.
        foreach (var slot in new[] { lowerSeam, upperSeam })
            slots[slot] = slots[slot] with { ParameterCurve = new BoundedUvCurve(RetainedRingTrimBasis(slots[slot].ParameterCurve), interval) };
        if (!CurveGapQueries.TryBoundLiftGapInDomain(rail.Curve, railTrim, face.NurbsForm, modeled, rail.Interval,
                tolerance, token, out var lift, allowPolynomialTaylor: true, usePolynomialPieces: true) || !(lift <= tolerance))
            return false;
        slots[nearSlot] = slots[nearSlot] with { ParameterCurve = railTrim };
        var changed = new BrepFace(face.NurbsForm, [loopId], face.FirstSideIsReversed, face.MassAttribute, modeled, cylinder)
            .WithTolerance(face.Tolerance);
        prepared = new(changed, loopId, slots, seamId, (seam with { Interval = interval })
            .WithNativeCarrier(seam.IsNativeBareLine, seam.NativeLineBasis));
        return true;

        double Across(Point3d uv) => swapped ? uv.X : uv.Y;

        bool MatchesSeamUse(BrepEdgeUseReference use) => use.LoopIndex == 0 &&
            (use.TrimIndex == lowerSeam || use.TrimIndex == upperSeam) && slots[use.TrimIndex].IsReversed == use.IsUpper;

        static bool StrictlyBetween(double value, double first, double last) =>
            Math.Min(first, last) < value && value < Math.Max(first, last);
    }

    private static bool ReadRetainedRingIsoEnds(ICurve3d uv, ParameterInterval clock, bool swapped, bool consumedRim, double axialRoundoff,
        out Point3d first, out Point3d last)
    {
        first = last = default;
        if (!clock.HasSameBounds(uv.DomainStart, uv.DomainEnd) ||
            BrepCurveGeometry.ReadExactAffineSpline(uv, clock) is not { } basis)
            return false;
        first = uv.Evaluate(clock.Min, SplineKnotSide.Right);
        last = uv.Evaluate(clock.Max, SplineKnotSide.Left);
        first = Canonical(first);
        last = Canonical(last);
        if (!(first.IsFinite && last.IsFinite && first.Z == 0 && last.Z == 0))
            return false;
        if (basis is { Degree: 1, ControlPoints.Length: 2 } &&
            (basis.Weights.IsEmpty || basis.Weights[0] == basis.Weights[1]))
            return true;

        // The Boolean's consumed rim can use a degree-elevated angular clock.
        // Each clamped positive-weight cubic cell must traverse its fixed-height iso line monotonically.
        if (!consumedRim || basis is not { Degree: 3, IsClamped: true, ControlPoints.Length: 13 } ||
            basis.Knots is not [_, _, _, _, var q, var q1, var q2, var m, var m1, var m2, var t, var t1, var t2, _, _, _, _] ||
            q != q1 || q != q2 || m != m1 || m != m2 || t != t1 || t != t2 ||
            !(basis.DomainStart < q && q < m && m < t && t < basis.DomainEnd) ||
            Canonical(basis.ControlPoints[0]) != first || Canonical(basis.ControlPoints[^1]) != last)
            return false;
        var direction = Math.Sign(last.X - first.X);
        if (direction == 0 || first.Y != last.Y)
            return false;
        foreach (var weight in basis.Weights)
            if (!(weight > 0))
                return false;
        var previous = first.X;
        foreach (var control in basis.ControlPoints[1..])
        {
            var point = Canonical(control);
            if (point.Z != 0 || Math.Abs(point.Y - first.Y) > axialRoundoff || !(direction * (point.X - previous) > 0))
                return false;
            previous = point.X;
        }
        return true;

        Point3d Canonical(Point3d point) => swapped ? new(point.Y, point.X, point.Z) : point;
    }

    private static ICurve3d RetainedRingTrimBasis(ICurve3d uv) => uv is BoundedUvCurve bounded ? bounded.Source : uv;

    private static bool TryCoverRetainedCylinderRingJunctions(Brep source, Brep candidate, BrepVertexId anchor,
        RingSideEdit first, RingSideEdit second, double tolerance, [NotNullWhen(true)] out Brep? covered)
    {
        covered = null;
        if (!KeepsShortenedMeridian(first) && !KeepsShortenedMeridian(second))
        {
            covered = candidate;
            return true;
        }

        // Only the two new rail contacts can have arithmetic gaps. The cylinder seam and both
        // of its authored UV curves keep their exact original clocks on the retained subspan.
        var added = new BrepVertexId(source.Vertices.Length);
        var a = candidate.GetVertex(anchor);
        var b = candidate.GetVertex(added);
        var scale = Math.Max(1, Math.Max(a.Point.MaximumMagnitude, b.Point.MaximumMagnitude));
        var roundoff = Math.Min(tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(1024) * scale));
        if (!(roundoff > 0 && double.IsFinite(roundoff)) ||
            !TryCoverTaperedWedgeRoundoff(candidate, [anchor, added], roundoff, out var vertices))
            return false;

        vertices[anchor.Index] = a with { Tolerance = Math.Max(a.Tolerance, vertices[anchor.Index].Tolerance) };
        vertices[added.Index] = b with { Tolerance = Math.Max(b.Tolerance, vertices[added.Index].Tolerance) };
        var result = new Brep(vertices, candidate.Edges.ToArray(), candidate.Loops.ToArray(), candidate.Faces.ToArray(),
            candidate.Shells.ToArray(), candidate.Regions.ToArray(), tolerance: candidate.Tolerance);
        if (!result.CheckBrep(BrepValidationLevel.Full).IsValid || !result.CheckOutwardSolid().IsOutward)
            return false;
        covered = result;
        return true;

        bool KeepsShortenedMeridian(RingSideEdit edit)
        {
            if (edit.Seam is not { } seam || source.GetEdge(seam) is not { Curve: LineSegment3d } before)
                return false;
            var retained = candidate.GetEdge(seam);
            return ReferenceEquals(before.Curve, retained.Curve) && retained.Interval == edit.ContinuedSeam.Interval &&
                retained.Interval != before.Interval && retained.Interval.IsContainedBy(before.Interval) &&
                (retained.Interval.Min == before.Interval.Min || retained.Interval.Max == before.Interval.Max);
        }
    }
}
