// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/query/api_queries.rs::edge_trim_gap_bound and blend/blend_corner/proved_trim.rs::proved_trim_gap.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static bool HasPlaneToRuledSplineRound(BrepFace face) =>
        face.ProceduralBlend is { HasVerifiedSplineForm: true, Definition: CircularRoundSurface3d round } &&
        (round.First.Surface is PlanarSurface3d && IsRuledCubic(round.Second.Surface) ||
         round.Second.Surface is PlanarSurface3d && IsRuledCubic(round.First.Surface));

    private static bool IsRuledCubic(ISurface3d surface) => surface is BSplineSurface { Weights.IsEmpty: true } spline &&
        (spline.DegreeU, spline.DegreeV) is (1, 3) or (3, 1);

    private bool TryCertifyRuledRoundJoinGap(BrepEdgeId edge, double within, CancellationToken cancellationToken)
    {
        if (GetRadialEdgeUses(edge) is not [var a, var b] || a.Face == b.Face || !HasTrim(a) || !HasTrim(b))
            return false;
        var first = GetFace(a.Face);
        var second = GetFace(b.Face);
        if (HasPlaneToRuledSplineRound(first) && HasPlaneToRuledSplineRound(second))
            return TryBoundEdgeTrimGap(edge, within, out _, cancellationToken);

        // The cap and its rolling-ball rail can share hundreds of cubic spans.
        // A failed foot refinement leaves no distance witness. Certify both
        // authored lifts, charging the entire form deviation to the edge zone.
        return (IsRoundedCap(first, second) || IsRoundedCap(second, first)) &&
            TryBoundEdgeTrimGap(edge, Math.Min(within, GetEdge(edge).Tolerance), out _, cancellationToken,
                usePiecewiseSplineProof: true);

        bool HasTrim(BrepEdgeUseReference use) =>
            GetLoop(GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve is not null;

        static bool IsRoundedCap(BrepFace cap, BrepFace lip) => cap.Plane is not null &&
            lip.ProceduralBlend is
        {
            HasVerifiedSplineForm: true, HasSectionContinuation: false,
            Definition: CircularRoundSurface3d
            {
                RadiusLaw: null,
                First.Surface: HomogeneousBSplineSurface { DegreeU: 3, DegreeV: 1 } or BSplineSurface { DegreeU: 3, DegreeV: 1 },
                Second.Surface: BSplineSurface { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2 },
            },
        };
    }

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
    /// On explicit affine faces, it also certifies polyline lifts from matching piecewise-linear UV trims.
    /// Ordinary spline faces are evaluated on their authored form within the modeled UV rectangle.
    /// This includes spline faces with adopted screw wall labels.
    /// The bound for a retained blend includes the certified distance from its modeled spline form.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or maximum gap is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryBoundEdgeTrimGap(BrepEdgeId edge, double within, out double upperBound,
        CancellationToken cancellationToken = default) =>
        TryBoundEdgeTrimGap(edge, within, out upperBound, cancellationToken, usePiecewiseSplineProof: false);

    private bool TryBoundEdgeTrimGap(BrepEdgeId edge, double within, out double upperBound, CancellationToken cancellationToken,
        bool usePiecewiseSplineProof)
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
                else if (parameters is NormalizedCurveSpan normalized)
                {
                    // A reversed sewn occurrence can already have the edge clock while
                    // its affine wrapper still hides the UV net from the whole-lift proof.
                    if (BrepCurveGeometry.ReadUnitBezierSpan(normalized) is not { } authored)
                        return false;
                    parameters = authored;
                }
                var blend = face.ProceduralBlend;
                var form = blend is not null ? face.Surface : face.NurbsForm;
                var domain = face.ModeledDomain ?? form.ActiveSurfaceBounds;
                var deviation = blend?.FormDeviationBound ??
                    (face.Plane is { } plane ? BoundEdgeTrimPlaneForm(plane, form) : 0);
                var room = ((RoundedInterval)within).TightSubtract(deviation).Low;
                double lift;
                if (!(room > 0 && double.IsFinite(room)) ||
                    !(face.Plane is { } affine &&
                        (blend is null && source is Polyline3d polyline &&
                            TryBoundPlanarPolylineTrim(polyline, trim, affine, domain, range, room, out lift, cancellationToken) ||
                            TryBoundSharedWeightPlanarTrim(source, parameters, affine, domain, range, room, out lift))) &&
                    !CurveGapQueries.TryBoundLiftGapInDomain(source, parameters, form, domain, range, room,
                        cancellationToken, out lift, allowPolynomialTaylor: true, usePolynomialPieces: usePiecewiseSplineProof || blend is not null))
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

    internal static bool TryBoundPlanarPolylineTrim(Polyline3d polyline, ICurve3d trim, PlanarSurface3d plane,
        Bounds2d domain, ParameterInterval range, double within, out double bound, CancellationToken cancellationToken = default)
    {
        bound = 0;
        var authored = trim is BoundedUvCurve bounded ? bounded.Source : trim;
        if (authored is not BSplineCurve2d { Degree: 1 } guide || guide.ControlPoints.Length != polyline.Points.Length ||
            guide.Knots[0] != polyline.DomainStart || guide.Knots[^1] != polyline.DomainEnd || !domain.IsValid ||
            range.Min < polyline.DomainStart || range.Max > polyline.DomainEnd ||
            range.Min < trim.DomainStart || range.Max > trim.DomainEnd)
            return false;

        var origin = new RoundedVector3d(plane.Origin);
        var u = new RoundedVector3d(plane.AxisU);
        var v = new RoundedVector3d(plane.AxisV);
        var largest = 0d;
        // Both curves are linear between matching integer knots. Their affine lift residuals
        // are convex combinations of these control residuals, including on clipped spans.
        for (var i = 0; i < guide.ControlPoints.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uv = guide.ControlPoints[i];
            if (guide.Knots[i + 1] != i || !domain.Contains(uv))
                return false;
            var residual = (origin + u * uv.X + v * uv.Y - new RoundedVector3d(polyline.Points[i])).ScaledLength().High;
            if (!(residual <= within))
                return false;
            largest = Math.Max(largest, residual);
        }
        bound = largest;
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
        bool allowPolynomialTaylor = false, bool usePolynomialPieces = false)
    {
        upperBound = 0;
        if (ReadGapSpline(source) is not { } spatial || ReadGapSpline(parameters) is not { } guide ||
            !ContainsGapRange(spatial, range) || !ContainsGapRange(guide, range))
            return false;

        // Keep the authored net for evaluation and let the existing proof restrict the UV lift.
        var window = target.ValidateActiveDomain(domain, nameof(domain));
        if (usePolynomialPieces && spatial is BSplineCurve spline)
        {
            var affine = guide as BSplineCurve;
            if (affine is null && parameters is BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 } linear)
                linear.EmbeddedCurve.TryToBSplineCurve(out affine);
            if (affine is not null &&
                TryProveClampedIsocurveLift(spline, affine, target, window, range, within, cancellationToken, out upperBound))
                return true;
        }
        if (new LiftGapSearch(spatial, target, window, guide, null, Math.Min(1e-9, within / 16), within, cancellationToken,
                usePolynomialPieces)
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

    private static bool TryProveClampedIsocurveLift(BSplineCurve source, BSplineCurve guide, BSplineSurface surface,
        Bounds2d window, ParameterInterval range, double limit, CancellationToken cancellationToken, out double bound)
    {
        bound = 0;
        if (guide is not { Degree: 1, ControlPoints.Length: 2, IsClamped: true } ||
            (!guide.Weights.IsEmpty && guide.Weights[0] != guide.Weights[1]))
            return false;
        var a = guide.ControlPoints[0];
        var b = guide.ControlPoints[1];
        if (a.Z != 0 || b.Z != 0)
            return false;

        // The guide's varying coordinate is its own intrinsic clock. At a clamped
        // fixed endpoint the isocurve copies the authored control row exactly.
        if (a.X == b.X && a.Y == guide.DomainStart && b.Y == guide.DomainEnd && window.U.Contains(a.X) &&
            range.IsContainedBy(window.V) && (a.X == surface.KnotsU[0] || a.X == surface.KnotsU[^1]))
            return TryProveSplineCorrespondence(source, surface.CreateIsoCurveAtU(a.X), range, limit, cancellationToken, out bound);
        return a.Y == b.Y && a.X == guide.DomainStart && b.X == guide.DomainEnd && window.V.Contains(a.Y) &&
            range.IsContainedBy(window.U) && (a.Y == surface.KnotsV[0] || a.Y == surface.KnotsV[^1]) &&
            TryProveSplineCorrespondence(source, surface.CreateIsoCurveAtV(a.Y), range, limit, cancellationToken, out bound);
    }
}
