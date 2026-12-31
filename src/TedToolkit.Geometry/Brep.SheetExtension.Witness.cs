// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/trim_extend/curved.rs::moved_edge_gap and
// query/curve_surface_gap.rs::bisected_surface_gap_bound.

namespace TedToolkit.Geometry;

/// <summary>Evidence about a fitted extension edge relative to its support.</summary>
public enum MovedSheetEdgeWitness
{
    /// <summary>No enclosure was obtained. The extension retains its measured fit checks.</summary>
    Unproved,
    /// <summary>The full fitted interval has a bound within the body tolerance.</summary>
    WithinTolerance,
    /// <summary>An endpoint residual or a closed proof piece exceeds the tolerance.</summary>
    PastTolerance,
}

public sealed partial class Brep
{
    /// <summary>Checks a fitted extension edge on a face's untrimmed spline support.</summary>
    /// <param name="face">The face whose full support carries the extension.</param>
    /// <param name="piece">The spatial spline fitted through the offset stations.</param>
    /// <param name="cancellationToken">Cancels projection and subdivision.</param>
    /// <returns>The whole-piece evidence at the body's model-space tolerance. A procedural blend whose
    /// net approximates its definition, or an open proof at the work limit, returns <see cref="MovedSheetEdgeWitness.Unproved"/>.</returns>
    /// <remarks>An over-limit result is the continuation solver's refusal predicate for the chosen
    /// closest-point correspondence. The winding of trim loops does not enter this check.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face does not belong to the body.</exception>
    /// <exception cref="ArgumentNullException">The supplied piece is null.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public MovedSheetEdgeWitness GetMovedSheetEdgeWitness(BrepFaceId face, BSplineCurve piece,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentNullException.ThrowIfNull(piece);
        var wall = RequireFaceForQuery(face);
        if (wall.ProceduralBlend is not null || wall.ProceduralSweep is not null ||
            wall.DraftedSurface is not null || wall.SurfaceLabel is not null && !IsExactMovedEdgeSupport(wall))
            return MovedSheetEdgeWitness.Unproved;
        return CurveGapQueries.ReadMovedEdgeWitness(piece, wall.NurbsForm, Tolerance, cancellationToken, wall.Plane);
    }

    // trim_extend/curved.rs::moved_edge_gap excludes procedural blends. The zero-residual
    // cases in curve_surface_gap.rs::net_to_surface_bound apply to the support's
    // own net. Reconstruct it before trusting a label on a transported face.
    private static bool IsExactMovedEdgeSupport(BrepFace wall)
    {
        var clock = wall.NurbsForm.ActiveSurfaceBounds;
        if (wall.ScrewSweepDefinition is not null || wall.Surface.ActiveSurfaceBounds != clock)
            return false;

        try
        {
            if (wall.SurfaceLabel is LinearExtrusionFaceLabel { SplineAxesSwapped: false, Extrusion.Profile: BSplineCurve } extrusion)
                return clock == extrusion.AnalyticDomain &&
                    SameSplineChart(wall.NurbsForm, extrusion.Extrusion.ToSplineForm(clock));

            var label = wall.SurfaceLabel;
            Bounds2d authored;
            if (label is SphereFaceLabel or TorusFaceLabel)
                authored = new(QuarterArcs(clock.U), QuarterArcs(clock.V));
            else if (label is RevolutionFaceLabel { Revolution: { } revolution })
            {
                var along = revolution.ProfileParameterFirst ? clock.U : clock.V;
                if (revolution.Profile is Circle3d or Ellipse3d)
                    along = QuarterArcs(along);
                authored = revolution.ProfileParameterFirst
                    ? new(along, QuarterArcs(clock.V))
                    : new(QuarterArcs(clock.U), along);
            }
            else
                return false;

            // SurfaceSplineForm.Create uses one spline unit per quarter turn.
            // Rebuild entire enclosing arcs, then cut the original knot times.
            // Multiplying a fractional spline parameter by π/2 would move it.
            var source = SurfaceSplineForm.Create(label, authored).Spline;
            return SameSplineChart(wall.NurbsForm, source.ActiveSurfaceBounds == clock ? source : source.Extract(clock));
        }
        catch (Exception unavailable) when (unavailable is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }

        static ParameterInterval QuarterArcs(ParameterInterval chart) =>
            new(Math.Floor(chart.Min) * ConicSplineForm.QuarterTurn, Math.Ceiling(chart.Max) * ConicSplineForm.QuarterTurn);
    }
}

public static partial class CurveGapQueries
{
    internal static MovedSheetEdgeWitness ReadMovedEdgeWitness(BSplineCurve curve, BSplineSurface support,
        double tolerance, CancellationToken token, PlanarSurface3d? plane = null)
    {
        token.ThrowIfCancellationRequested();
        var gap = plane is null ? 0 : MovedPlaneGap(plane, support);
        if (!double.IsFinite(gap))
            return MovedSheetEdgeWitness.Unproved;
        if (CoversBilinearGap(curve, support, tolerance, gap, token))
            return MovedSheetEdgeWitness.WithinTolerance;

        // curve_surface_gap.rs::bisected_surface_gap_bound. The definition
        // consumes part of the allowance. The fit floor keeps its input scale.
        var limit = gap == 0 ? tolerance : ((RoundedInterval)tolerance - gap).Low;
        return new LiftGapSearch(curve, support, support.ActiveSurfaceBounds, null, null, .01 * tolerance, tolerance, token)
            .ReadMovedEdgeWitness(curve, support, tolerance, limit, gap, token);
    }

    private sealed partial class LiftGapSearch
    {
        // Each cut is a required C0 corner or an equal subinterval. Drop first at
        // the middle and seed the next drops toward each end from their neighbor.
        internal MovedSheetEdgeWitness ReadMovedEdgeWitness(BSplineCurve curve, BSplineSurface support, double tolerance, double limit,
            double definitionGap, CancellationToken token)
        {
            var low = curve.DomainStart;
            var high = curve.DomainEnd;
            var cuts = new SortedSet<double>();
            for (var i = 0; i < FirstPieces; i++)
                cuts.Add(low + (high - low) * i / FirstPieces);
            cuts.Add(high);
            var knots = curve.Knots;
            for (var i = curve.Degree + 1; i < curve.ControlPoints.Length;)
            {
                var j = i + 1;
                while (j < knots.Length && knots[j] == knots[i])
                    j++;
                if (low < knots[i] && knots[i] < high && j - i >= curve.Degree)
                {
                    if (j - i > curve.Degree)
                        return MovedSheetEdgeWitness.Unproved;
                    cuts.Add(knots[i]);
                }
                i = j;
            }
            if (cuts.Count - 1 > MaxPieces)
                return MovedSheetEdgeWitness.Unproved;
            var stations = cuts.ToArray();
            var sites = new GapSite[stations.Length];
            var center = sites.Length / 2;
            for (var i = center; i < sites.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                if (!ReadSeed(stations[i], out sites[i], i == center ? null : sites[i - 1].Foot))
                    return MovedSheetEdgeWitness.Unproved;
            }
            for (var i = center - 1; i >= 0; i--)
            {
                token.ThrowIfCancellationRequested();
                if (!ReadSeed(stations[i], out sites[i], sites[i + 1].Foot))
                    return MovedSheetEdgeWitness.Unproved;
            }

            var stack = new Stack<GapPiece>();
            for (var i = sites.Length - 1; i > 0; i--)
                stack.Push(new(sites[i - 1], sites[i], 0));
            var made = stack.Count;
            while (stack.TryPop(out var piece))
            {
                token.ThrowIfCancellationRequested();
                var endpoint = Math.Max(piece.A.Gap.High, piece.B.Gap.High);
                if (TryBoundCorrection(piece, out var correction, useDifferenceNets: true))
                {
                    if (endpoint > limit)
                        return MovedSheetEdgeWitness.PastTolerance;
                    var bound = ((RoundedInterval)endpoint + correction).High;
                    if (bound <= limit && (definitionGap == 0 || ((RoundedInterval)bound + definitionGap).High <= tolerance))
                        continue;
                    // With both thresholds at the body tolerance the relative term
                    // and the requested floor stay zero until an end goes over.
                    if (correction <= 1e-13)
                        return MovedSheetEdgeWitness.PastTolerance;
                }

                var mid = .5 * (piece.A.Parameter + piece.B.Parameter);
                if (!(piece.A.Parameter < mid && mid < piece.B.Parameter) || piece.Depth >= MaxDepth ||
                    made + 2 > MaxPieces || !TryReadSite(mid, out var at, Midpoint(piece.A.Foot, piece.B.Foot)))
                    return MovedSheetEdgeWitness.Unproved;
                made += 2;
                stack.Push(new(at, piece.B, piece.Depth + 1));
                stack.Push(new(piece.A, at, piece.Depth + 1));
            }
            return MovedSheetEdgeWitness.WithinTolerance;

            // Only a bisection drop may substitute the UV chord midpoint on failure.
            // A failed initial drop leaves the correspondence open, even with a hint.
            bool ReadSeed(double t, out GapSite site, Point2d? hint)
            {
                site = default;
                try
                {
                    if (!support.TryDropPoint(curve.Evaluate(t), out var drop, preferredParameters: hint))
                        return false;
                    var foot = support.ActiveSurfaceBounds.Clamp(drop.Parameters);
                    if (!SurfaceCertification.TryReadGapCurveJet(curve, t, 0, SplineKnotSide.Right, out var sourceJet) ||
                        !SurfaceCertification.TryReadGapSurfaceJet(support, foot.X, foot.Y, 0, out var supportJet))
                        return false;
                    var gap = (sourceJet.Position - supportJet.Position).Length();
                    site = new(t, foot, gap);
                    return gap.IsFinite;
                }
                catch (ArithmeticException)
                {
                    return false;
                }
            }
        }
    }
}
