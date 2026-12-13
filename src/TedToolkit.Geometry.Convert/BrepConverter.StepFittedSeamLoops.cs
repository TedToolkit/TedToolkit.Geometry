// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Extends the local following in solidcore-step/src/assembly/tracked.rs to an untrimmed STEP wire wall.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    internal static bool TryRecoverStepFittedSeamLoop(BSplineSurface spline, IReadOnlyList<EdgeRecord> edges,
        ParameterLoopUse[] boundary, double tolerance, [NotNullWhen(true)] out LoopRecord? loop,
        [NotNullWhen(true)] out double[]? gaps, out BSplineSurface? nativeSupport, out bool seatSeam,
        out bool completeNativeLoop, bool tryNativeSeam = true)
    {
        loop = null;
        gaps = null;
        nativeSupport = null;
        seatSeam = false;
        completeNativeLoop = false;
        // One repeated seam joins two two-piece rims. Every use needs reconstruction from its spatial edge.
        if (boundary.Length != 6 || boundary.Any(use => use.AuthoredCurve is not null) || !spline.Weights.IsEmpty ||
            spline.ControlPointCountU > 256 || spline.ControlPointCountV > 256)
            return false;

        var repeated = boundary.Select((use, i) => (use.Edge, Index: i)).GroupBy(use => use.Edge)
            .Where(group => group.Count() > 1).ToArray();
        if (repeated.Length != 1)
            return false;
        var indices = repeated[0].Select(use => use.Index).ToArray();
        if (indices.Length != 2 || indices[1] - indices[0] != 3 ||
            boundary[indices[0]].IsReversed == boundary[indices[1]].IsReversed)
            return false;

        var surface = new PeriodicSplineSurface3d(spline);
        var countV = spline.ControlPointCountV;
        if (!surface.IsPeriodicU || surface.IsPeriodicV ||
            !spline.ControlPoints[..countV].SequenceEqual(spline.ControlPoints[^countV..]))
            return false;
        var chart = spline.ActiveSurfaceBounds;
        if (!(chart.Width > 0 && chart.Height > 0 && double.IsFinite(chart.Width) && double.IsFinite(chart.Height)))
            return false;

        var uses = ReadParameterUses(edges, boundary, []);
        for (var i = 0; i < uses.Length; i++)
        {
            // STEP stores circles as rational quarter arcs. Reading the modeled edge verifies the positive-weight form against its label.
            var supported = uses[i].Edge.Curve switch
            {
                Circle3d or CircularArc3d => true,
                BSplineCurve curve => curve.ControlPoints.Length <= 256,
                HomogeneousBSplineCurve { Degree: 2 } circle =>
                    edges[boundary[i].Edge].CurveLabel is CircleRecord && circle.ControlPoints.Length <= 11,
                _ => false,
            };
            if (!supported)
                return false;
        }
        var seam = uses[indices[0]].Edge;
        if (seam.Curve is not BSplineCurve spatialSeam)
            return false;

        var current = edges[boundary[indices[0]].Edge].Tolerance;
        if (tryNativeSeam && current <= tolerance &&
            TryDropNativeStepSeam(spline, surface, seam, spatialSeam, tolerance, out var reseated,
                out var lower, out var upper, out var measuredGap, out var clipped))
        {
            if (TryFitNativeRawLoop(reseated, lower, upper, measuredGap, clipped, out loop, out gaps))
            {
                nativeSupport = reseated;
                completeNativeLoop = true;
                return true;
            }
            if (TryFitNativeLoop(reseated, lower, upper, measuredGap, clipped, out loop, out gaps))
            {
                nativeSupport = reseated;
                seatSeam = clipped;
                return true;
            }
        }

        var firstSide = new Bounds2d(chart.U.Min, chart.V.Min, chart.U.Min, chart.V.Max);
        if (!SurfaceParameterCurves.TryReadFittedSplineTrimAnchor(surface, seam, firstSide, seam.Interval.Min, tolerance, out var a) ||
            !SurfaceParameterCurves.TryReadFittedSplineTrimAnchor(surface, seam, firstSide, seam.Interval.Max, tolerance, out var b) ||
            a.Y == b.Y || !SurfaceParameterCurves.TryFollowFittedSplineTrim(surface, seam, firstSide, a, b,
                backward: false, tolerance, out var low, out var seamGap) || !IsMonotone(low, inU: false, increasing: a.Y < b.Y))
            return false;

        return TryFitLoop(surface, chart, low, SeamLine(low, chart.U.Max), seamGap, out loop, out gaps);

        bool TryFitNativeRawLoop(BSplineSurface support, BSplineCurve2d lower, BSplineCurve2d upper,
            double seamGap, bool clipped, [NotNullWhen(true)] out LoopRecord? fitted,
            [NotNullWhen(true)] out double[]? measured)
        {
            fitted = null;
            measured = null;
            var provider = ReadNativeStepTrimProvider(support);
            if (provider is null)
                return false;
            var periodic = new PeriodicSplineSurface3d(support);
            var authored = (SurfaceParameterEdgeUse[])uses.Clone();
            var gapsByUse = new double[uses.Length];
            BSplineCurve2d first = upper, second = upper;
            if (!clipped && (lower.Degree > 1 || upper.Degree > 1))
            {
                if (!TrySelectStepSeamCopies(support, periodic, seam, lower, upper, out var firstIsLower))
                    return false;
                (first, second) = firstIsLower ? (lower, upper) : (upper, lower);
            }
            authored[indices[0]] = authored[indices[0]] with { AuthoredCurve = first };
            authored[indices[1]] = authored[indices[1]] with { AuthoredCurve = second };
            gapsByUse[indices[0]] = gapsByUse[indices[1]] = seamGap;
            for (var i = 0; i < authored.Length; i++)
            {
                if (authored[i].AuthoredCurve is not null)
                    continue;
                if (!TryDropNativeStepRawBoundary(provider, uses[i].Edge, edges[boundary[i].Edge].Tolerance,
                        tolerance, out var raw, out gapsByUse[i]))
                    return false;
                authored[i] = authored[i] with { AuthoredCurve = raw };
            }

            // The temporary provider exports a closed loop in its own chart. STEP assembly
            // receives its occurrences in file order and closes them again before retracking.
            if (!SurfaceParameterCurves.TryRecoverLoop(periodic, authored, out var exported, tolerance))
                return false;
            for (var i = 0; i < exported.Length; i++)
                authored[i] = authored[i] with { AuthoredCurve = exported[i] };
            if (!SurfaceParameterCurves.TryRecoverLoop(periodic, authored, out var continuous, tolerance))
                return false;
            var curves = SurfaceParameterCurves.RetrackStepSplineBoundary(periodic, authored, continuous);
            ConstrainNativeStepSeamRounding(support.ActiveSurfaceBounds, authored, curves);
            fitted = WriteParameterLoop(boundary, curves);
            measured = gapsByUse;
            return true;
        }

        bool TryFitNativeLoop(BSplineSurface support, BSplineCurve2d lower, BSplineCurve2d upper, double gap, bool clipped,
            [NotNullWhen(true)] out LoopRecord? fitted, [NotNullWhen(true)] out double[]? liftGaps)
        {
            fitted = null;
            liftGaps = null;
            var periodic = new PeriodicSplineSurface3d(support);
            var domain = support.ActiveSurfaceBounds;
            if (clipped)
            {
                // Establish the rims' chart representatives from the two boundary lines. Use the
                // unseated source curves for edge reach before assembly seats these occurrences.
                if (!TryFitLoop(periodic, domain, SeamLine(lower, domain.U.Min), SeamLine(upper, domain.U.Max),
                        gap, out fitted, out liftGaps))
                    return false;
                var trims = fitted.Trims.ToBuilder();
                foreach (var i in indices)
                {
                    var seated = (SplineCurve2dRecord)trims[i].ParameterCurve!;
                    var source = seated.Controls[0].X == domain.U.Min ? lower : upper;
                    trims[i] = trims[i] with { ParameterCurve = UvCurveConverter.ToRecord(source) };
                }
                fitted = fitted with { Trims = trims.MoveToImmutable() };
                return true;
            }

            int? lowerUse = null;
            if (lower.Degree > 1 || upper.Degree > 1)
            {
                if (!TrySelectStepSeamCopies(support, periodic, seam, lower, upper, out var firstIsLower))
                    return false;
                lowerUse = firstIsLower ? indices[0] : indices[1];
            }
            return TryFitLoop(periodic, domain, lower, upper, gap, out fitted, out liftGaps, lowerUse);
        }

        bool TryFitLoop(PeriodicSplineSurface3d support, Bounds2d domain, BSplineCurve2d low, BSplineCurve2d high, double seamGap,
            [NotNullWhen(true)] out LoopRecord? fitted, [NotNullWhen(true)] out double[]? liftGaps, int? lowerUse = null)
        {
            for (var attempt = 0; attempt < 2; attempt++)
            {
                var first = indices[attempt];
                var opposite = indices[1 - attempt];
                if (lowerUse is { } selected && first != selected)
                    continue;
                var curves = new BSplineCurve2d[uses.Length];
                var measured = new double[uses.Length];
                curves[first] = low;
                curves[opposite] = high;
                measured[first] = measured[opposite] = seamGap;
                if (!FollowRim(support, domain, first, opposite, increasing: true, curves, measured, out var rising) ||
                    !FollowRim(support, domain, opposite, first, increasing: false, curves, measured, out var falling) ||
                    !(rising.Max < falling.Min || falling.Max < rising.Min))
                    continue;

                // Each rim traverses the full periodic coordinate once. The disjoint transverse hulls
                // and exact paired UV endpoints keep the simple strip loop in the original rectangle.
                fitted = WriteParameterLoop(boundary, curves);
                liftGaps = measured;
                return true;
            }

            fitted = null;
            liftGaps = null;
            return false;
        }

        bool FollowRim(PeriodicSplineSurface3d support, Bounds2d domain, int first, int opposite,
            bool increasing, BSplineCurve2d[] curves, double[] measured,
            out ParameterInterval transverse)
        {
            transverse = ParameterInterval.Empty;
            var from = SurfaceParameterCurves.TrackUseEnd(curves[first], uses[first].Edge.IsReversed, end: true);
            var to = SurfaceParameterCurves.TrackUseEnd(curves[opposite], uses[opposite].Edge.IsReversed, end: false);
            var rimChart = from.Y == to.Y && (from.Y == domain.V.Min || from.Y == domain.V.Max)
                ? new Bounds2d(domain.U.Min, from.Y, domain.U.Max, from.Y) : domain;
            for (var i = (first + 1) % uses.Length; i != opposite; i = (i + 1) % uses.Length)
            {
                var edge = uses[i].Edge;
                var last = (i + 1) % uses.Length == opposite;
                if (!SurfaceParameterCurves.TryFollowFittedSplineTrim(support, edge, rimChart, from, last ? to : null,
                        edge.IsReversed, tolerance, out var curve, out var gap) ||
                    !IsMonotone(curve, inU: true, increasing: increasing != edge.IsReversed))
                    return false;
                curves[i] = curve;
                measured[i] = gap;
                foreach (var point in curve.ControlPoints)
                    transverse = transverse.Include(point.Y);
                from = SurfaceParameterCurves.TrackUseEnd(curve, edge.IsReversed, end: true);
            }
            return from == to;
        }

        static bool IsMonotone(BSplineCurve2d curve, bool inU, bool increasing)
        {
            var controls = curve.ControlPoints;
            if (Along(controls[0]) == Along(controls[^1]))
                return false;
            for (var i = 1; i < controls.Length; i++)
                if (increasing ? Along(controls[i]) < Along(controls[i - 1]) : Along(controls[i]) > Along(controls[i - 1]))
                    return false;
            var knots = curve.Knots;
            for (var i = curve.Degree; i < controls.Length; i++)
                if (knots[i] < knots[i + 1] && Along(controls[i - curve.Degree]) == Along(controls[i]))
                    return false;
            return true;

            double Along(Point2d point) => inU ? point.X : point.Y;
        }
    }

    // Adapts solidcore-step/assembly/seams.rs::start_splines_clear_of_faces and the regular
    // whole-drop route in solidcore/topology/edgeuse/p3.rs::create_uv_trim_curve_fitted.
    private static bool TryDropNativeStepSeam(BSplineSurface spline, PeriodicSplineSurface3d surface,
        SurfaceBoundaryEdge seam, BSplineCurve spatialSeam, double tolerance, [NotNullWhen(true)] out BSplineSurface? support,
        [NotNullWhen(true)] out BSplineCurve2d? lower, [NotNullWhen(true)] out BSplineCurve2d? upper, out double gap,
        out bool clipped)
    {
        support = null;
        lower = upper = null;
        gap = 0;
        clipped = false;
        try
        {
            var range = seam.Interval;
            var domain = spline.ActiveSurfaceBounds;
            if (!spline.TryProjectNativeStepSeamMidpoint(spatialSeam, range, out var seamU))
            {
                var midpoint = seam.Curve.Evaluate(range.Midpoint);
                if (!new SurfaceProjector(surface).TryProject(midpoint, out var foot))
                    return false;
                seamU = foot.Parameters.X;
            }

            // SmlibImportTrims::cover_gaps samples the bare edge and converts its allowance
            // to a zone by halving it. Sample the same physical carrier before moving the seam.
            if (!seam.Curve.TrySampleSurfaceGaps(spline, out var witness, range, domain))
                return false;
            var rawAllowance = Math.Max(tolerance, 3 * witness.Maximum.Target.Distance);
            if (!(rawAllowance <= 1))
                return false;

            var u = domain.U.Min + PeriodicParameterMath.PositiveRemainder(seamU - domain.U.Min, domain.U.Length);
            var slack = 1e-9 * domain.U.Length;
            var moved = u - domain.U.Min <= slack || domain.U.Max - u <= slack
                ? spline : spline.RestartNativeStepPolynomialU(u) ?? spline.MoveClosedUSeam(u);
            if (moved is null)
                return false;
            var chart = moved.ActiveSurfaceBounds;
            var movedPeriodic = new PeriodicSplineSurface3d(moved);
            var side = new Bounds2d(chart.U.Min, chart.V.Min, chart.U.Min, chart.V.Max);
            if (!SurfaceParameterCurves.TryReadFittedSplineTrimAnchor(movedPeriodic, seam, side, range.Min, tolerance, out var start))
                return false;

            var zone = .5 * rawAllowance;
            if (moved.TryDropIsoCurve(spatialSeam, start, zone, out var drop, range, chart))
            {
                var end = drop.Trace.EvaluateUv(range.Max);
                if (end.X != start.X || end.Y == start.Y)
                    return false;
                lower = new BSplineCurve2d(1, [start, end], [range.Min, range.Min, range.Max, range.Max]);
                upper = SeamLine(lower, chart.U.Max);
                support = moved;
                gap = drop.MaximumSampledDistance;
                return true;
            }

            if (moved.TryDropRegularSeamPair(spatialSeam, range, start, zone, out var first, out var second))
            {
                lower = ReadParameters(first.Trace.ParameterCurve);
                upper = ReadParameters(second.Trace.ParameterCurve);
                support = moved;
                gap = Math.Max(first.MaximumSampledDistance, second.MaximumSampledDistance);
                return true;
            }

            var drops = moved.DropNativeClippedSeamRuns(spatialSeam, range, zone, .5 * tolerance);
            if (!TrySelectFullStepDropRun(moved, drops, zone, range, out var selected) || !selected.Weights.IsEmpty)
                return false;

            var seedU = selected.ControlPoints[0].X;
            var useLower = Math.Abs(seedU - chart.U.Min) <= Math.Abs(seedU - chart.U.Max);
            lower = ReadParameters(selected, useLower ? 0 : -chart.Width);
            upper = ReadParameters(selected, useLower ? chart.Width : 0);
            support = moved;
            gap = drops.Max(drop => drop.MaximumSampledDistance);
            clipped = true;
            return true;
        }
        catch (ArithmeticException)
        {
            // Use the fitted continuation when this drop cannot resolve both seam uses.
            return false;
        }

        static BSplineCurve2d ReadParameters(BSplineCurve curve, double shiftU = 0)
        {
            var source = curve.ControlPoints;
            var controls = new Point2d[source.Length];
            for (var i = 0; i < controls.Length; i++)
                controls[i] = new(source[i].X + shiftU, source[i].Y);
            return new(curve.Degree, controls, curve.Knots);
        }
    }

    private static BSplineCurve2d SeamLine(BSplineCurve2d curve, double u)
    {
        var controls = curve.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(u, controls[i].Y);
        return new(curve.Degree, controls, curve.Knots);
    }
}
