// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the paired edge lift proof in SolidCore's blend/blend_corner/proved_trim.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryBoundCylindricalBoreTrimGap(BrepEdgeId edge, double within, out double upperBound,
        CancellationToken cancellationToken = default)
    {
        upperBound = 0;
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)edge.Index >= (uint)_edges.Length || !(within > 0 && double.IsFinite(within)) ||
            !(Tolerance > 0 && double.IsFinite(Tolerance)))
            return false;
        var spatial = GetEdge(edge);
        if (spatial.StartVertex is not { } start || spatial.EndVertex is not { } end ||
            !(spatial.Interval.Length > 0 && double.IsFinite(spatial.Interval.Length)) ||
            !(spatial.Tolerance >= 0 && double.IsFinite(spatial.Tolerance)) ||
            GetRadialEdgeUses(edge) is not [var first, var second] || first.IsUpper == second.IsUpper)
            return false;

        var rim = start == end;
        var firstWall = GetFace(first.Face).SurfaceLabel is CylinderFaceLabel;
        var secondWall = GetFace(second.Face).SurfaceLabel is CylinderFaceLabel;
        if (rim ? first.Face == second.Face || firstWall == secondWall :
            first.Face != second.Face || !firstWall)
            return false;

        var budget = Math.Min(within, Tolerance);
        if (spatial.Tolerance > 0)
            budget = Math.Min(budget, spatial.Tolerance);
        try
        {
            if (!TryBoundUse(first, firstWall, out var firstBound, out var firstMaximumSide) ||
                !TryBoundUse(second, secondWall, out var secondBound, out var secondMaximumSide) ||
                !rim && firstMaximumSide == secondMaximumSide)
                return false;
            upperBound = Math.Max(firstBound, secondBound);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }

        bool TryBoundUse(BrepEdgeUseReference use, bool wall, out double bound, out bool maximumSide)
        {
            bound = 0;
            maximumSide = false;
            cancellationToken.ThrowIfCancellationRequested();
            var face = GetFace(use.Face);
            var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.Edge != edge || trim.ParameterCurve is not { } authored ||
                !spatial.Interval.HasSameBounds(authored.DomainStart, authored.DomainEnd) ||
                !(face.Tolerance >= 0 && double.IsFinite(face.Tolerance)) ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
                face.DraftedSurface is not null || face.OffsetDefinition is not null)
                return false;

            var allowed = face.Tolerance > 0 ? Math.Min(budget, face.Tolerance) : budget;
            var guide = authored is BoundedUvCurve bounded ? bounded.Source : authored;
            return wall
                ? TryBoundBoreWallTrim(face, spatial, guide, rim, allowed, out bound, out maximumSide, cancellationToken)
                : TryBoundBorePlanarRim(face, spatial, guide, allowed, out bound);
        }
    }

    private static bool TryBoundBoreWallTrim(BrepFace face, BrepEdge edge, ICurve3d guide, bool rim, double within,
        out double bound, out bool maximumSide, CancellationToken cancellationToken)
    {
        bound = 0;
        maximumSide = false;
        var form = face.NurbsForm;
        var domain = face.ModeledDomain ?? form.ActiveSurfaceBounds;
        var axialU = form is { DegreeU: 1, DegreeV: 2, ControlPointCountU: 2, ControlPointCountV: 9 };
        if ((!axialU && form is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 }) ||
            form.Weights.Length != 18 || face.Plane is not null || domain != form.ActiveSurfaceBounds ||
            form.KnotsU[0] != domain.U.Min || form.KnotsU[^1] != domain.U.Max ||
            form.KnotsV[0] != domain.V.Min || form.KnotsV[^1] != domain.V.Max ||
            guide is not BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 } line ||
            !IsBoreAffineClock(line.Knots, edge.Interval))
            return false;

        var fixedU = rim == axialU;
        var fixedAxis = fixedU ? domain.U : domain.V;
        var varying = fixedU ? domain.V : domain.U;
        var first = line.ControlPoints[0];
        var last = line.ControlPoints[1];
        var firstFixed = fixedU ? first.X : first.Y;
        maximumSide = firstFixed > fixedAxis.Midpoint;
        var station = maximumSide ? fixedAxis.Max : fixedAxis.Min;
        var reversed = (fixedU ? first.Y > last.Y : first.X > last.X);
        var beginning = reversed ? varying.Max : varying.Min;
        var ending = reversed ? varying.Min : varying.Max;
        var nominalStart = fixedU ? new Point2d(station, beginning) : new Point2d(beginning, station);
        var nominalEnd = fixedU ? new Point2d(station, ending) : new Point2d(ending, station);
        if (!TryReadBoreUvRoundoff(first.X, nominalStart.X, domain.U, out var u0) ||
            !TryReadBoreUvRoundoff(first.Y, nominalStart.Y, domain.V, out var v0) ||
            !TryReadBoreUvRoundoff(last.X, nominalEnd.X, domain.U, out var u1) ||
            !TryReadBoreUvRoundoff(last.Y, nominalEnd.Y, domain.V, out var v1) ||
            !TryBoundBoreSection(form, edge, fixedU, maximumSide, reversed, rim, varying, out var sectionGap))
            return false;

        // Both guides are affine in the intrinsic edge clock. Clamp only arithmetic roundoff,
        // so the UV deviation everywhere is no greater than its endpoint maximum.
        var hull = Bounds2d.Empty.Include(nominalStart).Include(nominalEnd)
            .Include(domain.Clamp(first)).Include(domain.Clamp(last));
        var proof = new SurfaceDropBoundaryRepair(form, domain, cancellationToken);
        if (!proof.TryBoundPartials(new(hull.Min.X, hull.Max.X), new(hull.Min.Y, hull.Max.Y), out var rates))
            return false;
        var debit = (RoundedInterval)Math.Max(u0, u1) * rates.X + (RoundedInterval)Math.Max(v0, v1) * rates.Y;
        bound = debit.TightAdd(sectionGap).High;
        return bound <= within;
    }

    private static bool TryBoundBoreSection(BSplineSurface form, BrepEdge edge, bool fixedU, bool maximumSide, bool reversed,
        bool rim, ParameterInterval varying, out double bound)
    {
        bound = 0;
        var count = fixedU ? form.ControlPointCountV : form.ControlPointCountU;
        var start = fixedU ? (maximumSide ? form.ControlPointCountU - 1 : 0) * form.ControlPointCountV :
            maximumSide ? form.ControlPointCountV - 1 : 0;
        var step = fixedU ? 1 : form.ControlPointCountV;
        if (reversed)
        {
            start += (count - 1) * step;
            step = -step;
        }

        if (!rim)
        {
            if (count != 2 || edge.Curve is not BSplineCurve { Degree: 1, ControlPoints.Length: 2 } seam ||
                !IsBoreAffineClock(seam.Knots, edge.Interval) || !HasConstantBoreWeights(seam.Weights) ||
                !(form.Weights[start] > 0 && form.Weights[start] == form.Weights[start + step]) ||
                !CurveGapQueries.TryBoundPointDistance(seam.ControlPoints[0], form.ControlPoints[start], out var a) ||
                !CurveGapQueries.TryBoundPointDistance(seam.ControlPoints[1], form.ControlPoints[start + step], out var b))
                return false;
            bound = Math.Max(a, b);
            return true;
        }

        var sectionKnots = fixedU ? form.KnotsV : form.KnotsU;
        if (count != 9 || edge.Curve is not HomogeneousBSplineCurve { Degree: 2, ControlPoints.Length: 9 } circle ||
            edge.Interval != varying || !HasSameBoreRimClock(circle.Knots, sectionKnots, varying, reversed))
            return false;

        // Positive matched weights and knots give the same rational basis on the edge and the boundary row.
        for (var i = 0; i < count; i++)
        {
            var index = start + i * step;
            var control = circle.ControlPoints[i];
            var weight = control.Weight;
            if (!(weight > 0 && double.IsFinite(weight)) || form.Weights[index] != weight)
                return false;
            var numerator = new RoundedVector3d(form.ControlPoints[index]) * weight;
            var gap = ((new RoundedVector3d(control.Numerator) - numerator) / weight).ScaledLength().High;
            if (!double.IsFinite(gap))
                return false;
            bound = Math.Max(bound, gap);
        }
        return true;
    }

    private static bool TryBoundBorePlanarRim(BrepFace face, BrepEdge edge, ICurve3d guide, double within, out double bound)
    {
        bound = 0;
        var form = face.NurbsForm;
        var domain = face.ModeledDomain ?? form.ActiveSurfaceBounds;
        if (face.Plane is not { } plane ||
            form is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2 } ||
            !form.Weights.IsEmpty || domain != form.ActiveSurfaceBounds ||
            edge.Curve is not HomogeneousBSplineCurve { Degree: 2, ControlPoints.Length: 9 } circle ||
            guide is not HomogeneousBSplineCurve2d { Degree: 2, ControlPoints.Length: 9 } uv ||
            !circle.Knots.SequenceEqual(uv.Knots) || !edge.Interval.HasSameBounds(circle.DomainStart, circle.DomainEnd))
            return false;

        var largest = 0d;
        var origin = new RoundedVector3d(plane.Origin);
        var axisU = new RoundedVector3d(plane.AxisU);
        var axisV = new RoundedVector3d(plane.AxisV);
        for (var i = 0; i < circle.ControlPoints.Length; i++)
        {
            var point = circle.ControlPoints[i];
            var parameter = uv.ControlPoints[i];
            var weight = point.Weight;
            if (!(weight > 0 && double.IsFinite(weight)) || parameter.Weight != weight ||
                !ContainsBoreWeightedCoordinate(parameter.Numerator.X, weight, domain.U) ||
                !ContainsBoreWeightedCoordinate(parameter.Numerator.Y, weight, domain.V))
                return false;

            // Affine lifting commutes with the common homogeneous basis.
            var lift = origin * weight + axisU * parameter.Numerator.X + axisV * parameter.Numerator.Y;
            var gap = ((new RoundedVector3d(point.Numerator) - lift) / weight).ScaledLength().High;
            if (!double.IsFinite(gap))
                return false;
            largest = Math.Max(largest, gap);
        }
        bound = ((RoundedInterval)largest).TightAdd(BoundEdgeTrimPlaneForm(plane, form)).High;
        return bound <= within;
    }

    private static bool IsBoreAffineClock(ReadOnlySpan<double> knots, ParameterInterval range) =>
        knots is [var a, var b, var c, var d] && a == range.Min && b == a && c == range.Max && d == c;

    private static bool HasConstantBoreWeights(ReadOnlySpan<double> weights) =>
        weights.IsEmpty || weights is [var a, var b] && a > 0 && double.IsFinite(a) && a == b;

    private static bool HasSameBoreRimClock(ReadOnlySpan<double> edge, ReadOnlySpan<double> section,
        ParameterInterval range, bool reversed)
    {
        if (!reversed)
            return edge.SequenceEqual(section);
        var sum = FloatingPointExpansion.AddWithResidual(range.Min, range.Max);
        if (edge.Length != section.Length || !double.IsFinite(sum.Sum) || !double.IsFinite(sum.Residual))
            return false;
        for (var i = 0; i < edge.Length; i++)
            if (FloatingPointExpansion.AddWithResidual(edge[i], section[^(i + 1)]) != sum)
                return false;
        return true;
    }

    private static bool TryReadBoreUvRoundoff(double actual, double nominal, ParameterInterval domain, out double bound)
    {
        bound = ((RoundedInterval)actual).TightSubtract(nominal).Magnitude;
        var roundoff = 32 * (double.BitIncrement(1d) - 1) * Math.Max(domain.Length, domain.MaximumMagnitude);
        return double.IsFinite(bound) && bound <= roundoff;
    }

    private static bool ContainsBoreWeightedCoordinate(double numerator, double weight, ParameterInterval domain) =>
        numerator >= ((RoundedInterval)domain.Min).TightMultiply(weight).High &&
        numerator <= ((RoundedInterval)domain.Max).TightMultiply(weight).Low;
}
