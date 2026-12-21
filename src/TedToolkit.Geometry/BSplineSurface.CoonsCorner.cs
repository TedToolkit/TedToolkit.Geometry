// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the four-sided corner path of SolidCore's nurbs/b_spline_surface_n_lib/p2.rs.

namespace TedToolkit.Geometry;

/// <summary>A spatial corner boundary and its UV trace on the adjacent support.</summary>
/// <param name="Boundary">The spatial boundary in increasing patch parameter order.</param>
/// <param name="Support">The UV trace with the same traversal direction, or null for a collapsed free side.</param>
/// <param name="IsFaceSide">Whether the adjacent support is a face of the body.</param>
public readonly record struct CoonsCornerSide(BSplineCurve Boundary, CurveOnSurface? Support, bool IsFaceSide = false)
{
    /// <summary>Uses the original spatial curve's exact halves for this side of a supported fan sheet.</summary>
    /// <remarks>Set this on the prepared face curves of an eased corner. Each retained half keeps its original
    /// degree, geometry and parameter interval, directed along the corresponding patch boundary.</remarks>
    public bool PreserveBoundaryCurve { get; init; }
}

public sealed partial class BSplineSurface
{
    internal const double CoonsCornerResolution = .5 * (Math.PI / 180);
    private const int CoonsSeamPieceBudget = 2048;
    private static ReadOnlySpan<int> CoonsCornerRefinements => [8, 16, 32, 64];

    /// <summary>Constructs a derivative-constrained Coons corner patch with adjoining supports.</summary>
    /// <param name="uAtMinimumV">The lower boundary, increasing in U.</param>
    /// <param name="uAtMaximumV">The upper boundary, increasing in U.</param>
    /// <param name="vAtMinimumU">The left boundary, increasing in V.</param>
    /// <param name="vAtMaximumU">The right boundary, increasing in V.</param>
    /// <param name="approximationTolerance">The positive model-space tolerance used to prepare the boundary curves.</param>
    /// <param name="tangencyToleranceRadians">The requested finite nonnegative normal angle tolerance.</param>
    /// <param name="cancellationToken">Cancels boundary preparation or candidate evaluation.</param>
    /// <returns>The patch on the unit square.</returns>
    /// <remarks>
    /// A supported corner uses the adjacent boundary tangents to fit the transverse fields.
    /// When all four sides have supports and at least one is marked as a body face,
    /// the face-side result must pass whole-seam certification against the ordinary
    /// patch's worst proved seam angle and the requested tolerance.
    /// If certification fails, the ordinary patch is returned.
    /// </remarks>
    /// <exception cref="ArgumentException">A side, trace, or meeting of two boundaries is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is nonfinite or outside its accepted range.</exception>
    /// <exception cref="ArithmeticException">A boundary or patch cannot be fitted with finite geometry.</exception>
    /// <exception cref="OperationCanceledException">The construction was canceled.</exception>
    public static BSplineSurface CreateCoonsCornerPatch(CoonsCornerSide uAtMinimumV, CoonsCornerSide uAtMaximumV,
        CoonsCornerSide vAtMinimumU, CoonsCornerSide vAtMaximumU, double approximationTolerance = 1e-6,
        double tangencyToleranceRadians = CoonsCornerResolution, CancellationToken cancellationToken = default)
    {
        if (!(approximationTolerance > 0 && double.IsFinite(approximationTolerance)))
            throw new ArgumentOutOfRangeException(nameof(approximationTolerance));
        if (!IsCoonsTolerance(tangencyToleranceRadians))
            throw new ArgumentOutOfRangeException(nameof(tangencyToleranceRadians));

        CoonsCornerSide[] sources = [vAtMinimumU, uAtMinimumV, vAtMaximumU, uAtMaximumV];
        var sides = new CornerPatchSide[sources.Length];
        var lo = new Point3d(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
        var hi = new Point3d(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity);
        var missing = 0;
        for (var i = 0; i < sides.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var side = ReadCornerSide(sources[i], approximationTolerance, cancellationToken);
            if (side.Trace is null)
            {
                missing++;
                if (side.IsFaceSide || side.Original.ControlPoints.ContainsAnyExcept(side.Original.ControlPoints[0]))
                    throw new ArgumentException("A side without a support must be an unmarked collapsed curve.");
            }
            sides[i] = side;
            foreach (var point in side.Boundary.ControlPoints)
            {
                lo = new(Math.Min(lo.X, point.X), Math.Min(lo.Y, point.Y), Math.Min(lo.Z, point.Z));
                hi = new(Math.Max(hi.X, point.X), Math.Max(hi.Y, point.Y), Math.Max(hi.Z, point.Z));
            }
        }
        if (missing > 1)
            throw new ArgumentException("A Coons corner requires at least three supported boundaries.");

        var tolerance = 1e-5 * hi.OffsetFrom(lo).MaximumMagnitude;
        var fields = PrepareCornerFields(sides, approximationTolerance, tangencyToleranceRadians, cancellationToken);
        var ordinary = BuildCornerPatch(fields, tolerance);
        var target = Math.Min(CoonsCornerResolution, tangencyToleranceRadians);
        var baseline = ImproveCornerTangency(ordinary, sides, target, cancellationToken);
        if (target == 0 || missing != 0 || !Array.Exists(sides, side => side.IsFaceSide))
            return baseline;

        try
        {
            for (var i = 0; i < fields.Length; i++)
                fields[i] = fields[i] with { IsFaceSide = sides[i].IsFaceSide };
            var twisted = BuildCornerPatch(fields, tolerance);
            return SelectFaceSideCorner(twisted, baseline, sides, target, cancellationToken);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            return baseline;
        }
    }

    private static CornerPatchSide ReadCornerSide(CoonsCornerSide source, double tolerance, CancellationToken token)
    {
        ArgumentNullException.ThrowIfNull(source.Boundary);
        var original = (source.Boundary.IsClamped ? source.Boundary :
            source.Boundary.Extract(new(source.Boundary.DomainStart, source.Boundary.DomainEnd))).Reparameterize(new(0, 1));
        var trace = source.Support;
        if (trace is not null)
            trace = new(trace.Surface, trace.ParameterCurve.Reparameterize(new(0, 1)), trace.SurfaceDomain);
        var boundary = original.Weights.IsEmpty ? original : original.ApproximateAsPolynomial(tolerance / 2);
        if (!original.Weights.IsEmpty && trace is not null)
            trace = RecoverCornerTrace(trace, boundary, tolerance, token);
        return new(original, boundary, trace, source.IsFaceSide);
    }

    private static CurveOnSurface RecoverCornerTrace(CurveOnSurface source, BSplineCurve curve, double tolerance,
        CancellationToken cancellationToken)
    {
        var seed = source.EvaluateUv(0);
        if (source.Surface.TryDropIsoCurve(curve, seed, tolerance, out var iso, surfaceDomain: source.SurfaceDomain))
            return iso.Trace;
        var drops = source.Surface.DropCurve(curve, SurfaceCurveDropBranchSelection.Closest, tolerance,
            new(0, 1), source.SurfaceDomain, keepDistant: true, cancellationToken);
        if (drops.Length != 0)
            return drops[0].Trace;
        throw new ArithmeticException("The polynomial boundary has no complete UV trace on its support.");
    }

    private static CoonsBoundary[] PrepareCornerFields(CornerPatchSide[] sides, double tolerance, double angle,
        CancellationToken cancellationToken)
    {
        var fields = new CoonsBoundary[4];
        for (var i = 0; i < fields.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var side = sides[i];
            var alongU = (i & 1) == 1;
            var lower = sides[alongU ? 0 : 1].Boundary;
            var upper = sides[alongU ? 2 : 3].Boundary;
            var across = i >= 2 ? 1d : 0d;
            BSplineCurve field;
            if (side.Trace is { } trace)
            {
                var source = SurfaceTangentField3d.CreateFromAdjacentCurves(trace, side.Boundary,
                    new(lower, across), new(upper, across), Math.Min(double.MaxValue, tolerance * 2));
                var cuts = new SortedSet<double>(side.Boundary.Knots.ToArray());
                cuts.RemoveWhere(knot => knot < 0 || knot > 1);
                field = CurveApproximation.ApproximateTangentField(source, angle, cuts.ToArray());
            }
            else
            {
                var a = lower.EvaluateWithDerivative(across).Derivative.AsPoint();
                var b = upper.EvaluateWithDerivative(across).Derivative.AsPoint();
                field = new(3, [a, a, b, b], [0, 0, 0, 0, 1, 1, 1, 1]);
            }
            fields[i] = new(side.Boundary, field);
        }
        return fields;
    }

    private static BSplineSurface BuildCornerPatch(CoonsBoundary[] fields, double tolerance) =>
        CreateCoonsPatch(fields[1], fields[3], fields[0], fields[2],
            new(CoonsDerivativeCompatibility.AdjustEndpointMagnitudes, UseUnitInterval: true, ModelTolerance: tolerance,
                KnotTolerance: 1e-8));

    private static BSplineSurface SelectFaceSideCorner(BSplineSurface twisted, BSplineSurface baseline, CornerPatchSide[] sides,
        double target, CancellationToken cancellationToken)
    {
        var lower = 0d;
        foreach (var side in sides)
            lower = Math.Max(lower, SeamContinuityQueries.GetNormalAngleLowerBound(side.Original, new(0, 1),
                baseline, side.Trace!.Surface, cancellationToken) ?? 0);
        var limit = Math.Min(lower, target);
        if (!(limit > 0))
            return baseline;
        if (CertifyCornerSeams(twisted, sides, limit, cancellationToken))
            return twisted;
        foreach (var spans in CoonsCornerRefinements)
        {
            var refined = RefineCornerSpans(twisted, spans);
            for (var grade = 0; grade <= 3; grade++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var graded = GradeCornerSpans(refined, sides, grade);
                var candidate = ProjectCornerSideRows(graded, sides, useFaceSides: true);
                if (candidate is not null && CertifyCornerSeams(candidate, sides, limit, cancellationToken))
                    return candidate;
            }
        }
        return baseline;
    }

    private static bool CertifyCornerSeams(BSplineSurface candidate, CornerPatchSide[] sides, double limit,
        CancellationToken cancellationToken)
    {
        var order = new (int Side, double Angle)[4];
        for (var i = 0; i < sides.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadCornerSeamScreen(candidate, sides[i], i, limit, cancellationToken) is not { } angle)
                return false;
            order[i] = (i, angle);
        }
        foreach (var (i, _) in order.OrderByDescending(item => item.Angle))
            if (!SeamContinuityQueries.IsNormalAngleWithin(sides[i].Original, new(0, 1), candidate,
                sides[i].Trace!.Surface, limit, CoonsSeamPieceBudget, cancellationToken))
                return false;
        return true;
    }

    private readonly record struct CornerPatchSide(BSplineCurve Original, BSplineCurve Boundary, CurveOnSurface? Trace,
        bool IsFaceSide);
}
