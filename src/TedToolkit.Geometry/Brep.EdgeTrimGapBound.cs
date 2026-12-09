// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/query/api_queries.rs::edge_trim_gap_bound and blend/blend_corner/proved_trim.rs::proved_trim_gap.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Bounds the largest pointwise gap between an edge and the lift of all its authored trims.</summary>
    /// <param name="edge">The spatial edge in this snapshot.</param>
    /// <param name="within">The finite nonnegative maximum permitted gap in model units.</param>
    /// <param name="upperBound">The certified upper bound on success, or zero on refusal.</param>
    /// <param name="cancellationToken">Cancels the occurrence checks and lift enclosure.</param>
    /// <returns>True when all stored trims are proved within the limit. An edge without a stored trim succeeds with zero.</returns>
    /// <remarks>
    /// Compares each trim and the spatial curve at the same intrinsic edge parameter over the whole edge interval.
    /// A trim can extend outside that interval. Reversing a face use does not reverse the paired curves.
    /// Supports segments and spline curves on affine planes, spline faces and retained certified procedural blends.
    /// Ordinary spline faces are evaluated on their authored form within the modeled UV rectangle.
    /// This includes spline faces with adopted screw wall labels.
    /// The bound for a retained blend includes the certified distance from its modeled spline form.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or maximum gap is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryBoundEdgeTrimGap(BrepEdgeId edge, double within, out double upperBound,
        CancellationToken cancellationToken = default)
    {
        if (!(within >= 0 && double.IsFinite(within)))
            throw new ArgumentOutOfRangeException(nameof(within));
        cancellationToken.ThrowIfCancellationRequested();
        var spatial = RequireEdgeForQuery(edge);
        var range = spatial.Interval;
        upperBound = 0;
        if (!(range.Length > 0 && double.IsFinite(range.Length)))
            return false;

        var largest = 0d;
        ICurve3d? source = null;
        try
        {
            foreach (var use in GetRadialEdgeUses(edge))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = GetFace(use.Face);
                var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                if (trim is null)
                    continue;
                if (!(trim.DomainStart <= range.Min && range.Max <= trim.DomainEnd) ||
                    face.ProceduralSweep is not null || face.DraftedSurface is not null || face.OffsetDefinition is not null)
                    return false;

                source ??= spatial.Curve is LineSegment3d line ? line.ToBSplineCurve() : spatial.Curve;
                var parameters = trim is BoundedUvCurve bounded ? bounded.Source : trim;
                if (parameters is LineSegment3d segment)
                    parameters = segment.ToBSplineCurve();
                var blend = face.ProceduralBlend;
                var form = blend is not null ? face.Surface : face.NurbsForm;
                var domain = face.ModeledDomain ?? form.ActiveSurfaceBounds;
                var deviation = blend?.FormDeviationBound ??
                    (face.Plane is { } plane ? BoundEdgeTrimPlaneForm(plane, form) : 0);
                var room = ((RoundedInterval)within).TightSubtract(deviation).Low;
                double lift;
                if (!(room > 0 && double.IsFinite(room)) ||
                    !(face.Plane is { } affine && TryBoundSharedWeightPlanarTrim(source, parameters, affine, domain, range, room, out lift)) &&
                    !CurveGapQueries.TryBoundLiftGapInDomain(source, parameters, form, domain, range, room,
                        cancellationToken, out lift, allowPolynomialTaylor: true))
                    return false;

                var total = ((RoundedInterval)lift).TightAdd(deviation).High;
                if (!(total <= within))
                    return false;
                largest = Math.Max(largest, total);
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        upperBound = largest;
        return true;
    }

    private static bool TryBoundSharedWeightPlanarTrim(ICurve3d source, ICurve3d parameters, PlanarSurface3d plane,
        Bounds2d domain, ParameterInterval range, double within, out double bound)
    {
        bound = 0;
        if (source is not BSplineCurve spline || parameters is not HomogeneousBSplineCurve2d guide || spline.Weights.IsEmpty ||
            spline.Degree != guide.Degree || !spline.Knots.SequenceEqual(guide.Knots) ||
            spline.ControlPoints.Length != guide.ControlPoints.Length ||
            range.Min < spline.DomainStart || spline.DomainEnd < range.Max || !domain.IsValid)
            return false;

        var origin = new RoundedVector3d(plane.Origin);
        var axisU = new RoundedVector3d(plane.AxisU);
        var axisV = new RoundedVector3d(plane.AxisV);
        for (var index = 0; index < spline.ControlPoints.Length; index++)
        {
            var control = guide.ControlPoints[index];
            var weight = spline.Weights[index];
            if (!(weight > 0 && control.Weight == weight) ||
                !IsInWeightedDomain(control.Numerator.X, weight, domain.U) ||
                !IsInWeightedDomain(control.Numerator.Y, weight, domain.V))
                return false;

            // Identical positive weights and knots give a common convex rational basis. Affine
            // lifting commutes with that basis, so the largest control residual bounds the full trim.
            var u = ((RoundedInterval)control.Numerator.X).TightDivide(weight);
            var v = ((RoundedInterval)control.Numerator.Y).TightDivide(weight);
            var lift = origin + axisU * u + axisV * v;
            var residual = (new RoundedVector3d(spline.ControlPoints[index]) - lift).ScaledLength().High;
            if (!(residual <= within))
                return false;
            bound = Math.Max(bound, residual);
        }
        return true;

        static bool IsInWeightedDomain(double numerator, double weight, ParameterInterval domain) =>
            numerator >= ((RoundedInterval)domain.Min).TightMultiply(weight).High &&
            numerator <= ((RoundedInterval)domain.Max).TightMultiply(weight).Low;
    }

    internal static double BoundEdgeTrimPlaneForm(PlanarSurface3d plane, BSplineSurface form)
    {
        var domain = form.ActiveSurfaceBounds;
        var origin = new RoundedVector3d(plane.Origin);
        var axisU = new RoundedVector3d(plane.AxisU);
        var axisV = new RoundedVector3d(plane.AxisV);
        var bound = 0d;
        // The affine chart and its bilinear form differ by a bilinear interpolation of the four corner errors.
        for (var i = 0; i < 4; i++)
        {
            var u = i < 2 ? domain.Min.X : domain.Max.X;
            var v = (i & 1) == 0 ? domain.Min.Y : domain.Max.Y;
            var difference = origin - new RoundedVector3d(form.ControlPoints[i]) + axisU * u + axisV * v;
            bound = Math.Max(bound, difference.ScaledLength().High);
        }
        return bound;
    }
}

public static partial class CurveGapQueries
{
    internal static bool TryBoundLiftGapInDomain(ICurve3d source, ICurve3d parameters, BSplineSurface target,
        Bounds2d domain, ParameterInterval range, double within, CancellationToken cancellationToken, out double upperBound,
        bool allowPolynomialTaylor = false)
    {
        upperBound = 0;
        if (ReadGapSpline(source) is not { } spatial || ReadGapSpline(parameters) is not { } guide ||
            !ContainsGapRange(spatial, range) || !ContainsGapRange(guide, range))
            return false;

        // Keep the authored net for evaluation and let the existing proof restrict the UV lift.
        var window = target.ValidateActiveDomain(domain, nameof(domain));
        if (new LiftGapSearch(spatial, target, window, guide, null, Math.Min(1e-9, within / 16), within, cancellationToken)
            .TryBound(range, out upperBound))
            return true;
        if (!allowPolynomialTaylor || spatial is not BSplineCurve || parameters is not BSplineCurve2d { Degree: 3 } trim ||
            target is not ({ DegreeU: 1, DegreeV: 2 } or { DegreeU: 2, DegreeV: 1 }))
            return false;

        // The polynomial control hull is inside the modeled chart, so the Taylor lift's clamping is inactive.
        foreach (var point in trim.ControlPoints)
            if (!window.Contains(point))
                return false;

        cancellationToken.ThrowIfCancellationRequested();
        var proved = new OffsetSurface3d(target, 0).TryCertifyLift(trim, spatial, range, within, out upperBound);
        cancellationToken.ThrowIfCancellationRequested();
        return proved;
    }
}
