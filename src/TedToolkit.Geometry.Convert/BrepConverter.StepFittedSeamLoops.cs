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
        [NotNullWhen(true)] out double[]? gaps)
    {
        loop = null;
        gaps = null;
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
        if (seam.Curve is not BSplineCurve)
            return false;

        var firstSide = new Bounds2d(chart.U.Min, chart.V.Min, chart.U.Min, chart.V.Max);
        if (!SurfaceParameterCurves.TryReadFittedSplineTrimAnchor(surface, seam, firstSide, seam.Interval.Min, tolerance, out var a) ||
            !SurfaceParameterCurves.TryReadFittedSplineTrimAnchor(surface, seam, firstSide, seam.Interval.Max, tolerance, out var b) ||
            a.Y == b.Y || !SurfaceParameterCurves.TryFollowFittedSplineTrim(surface, seam, firstSide, a, b,
                backward: false, tolerance, out var low, out var seamGap) || !IsMonotone(low, inU: false, increasing: a.Y < b.Y))
            return false;

        var highControls = low.ControlPoints.ToArray();
        for (var i = 0; i < highControls.Length; i++)
            highControls[i] = new(chart.U.Max, highControls[i].Y);
        var high = new BSplineCurve2d(low.Degree, highControls, low.Knots);
        for (var attempt = 0; attempt < 2; attempt++)
        {
            var first = indices[attempt];
            var opposite = indices[1 - attempt];
            var curves = new BSplineCurve2d[uses.Length];
            var measured = new double[uses.Length];
            curves[first] = low;
            curves[opposite] = high;
            measured[first] = measured[opposite] = seamGap;
            if (!FollowRim(first, opposite, increasing: true, curves, measured, out var rising) ||
                !FollowRim(opposite, first, increasing: false, curves, measured, out var falling) ||
                !(rising.Max < falling.Min || falling.Max < rising.Min))
                continue;

            // Each rim traverses the full periodic coordinate once. The disjoint transverse hulls
            // and exact paired UV endpoints keep the simple strip loop in the original rectangle.
            loop = WriteParameterLoop(boundary, curves);
            gaps = measured;
            return true;
        }
        return false;

        bool FollowRim(int first, int opposite, bool increasing, BSplineCurve2d[] curves, double[] measured,
            out ParameterInterval transverse)
        {
            transverse = ParameterInterval.Empty;
            var from = SurfaceParameterCurves.TrackUseEnd(curves[first], uses[first].Edge.IsReversed, end: true);
            var to = SurfaceParameterCurves.TrackUseEnd(curves[opposite], uses[opposite].Edge.IsReversed, end: false);
            var rimChart = from.Y == to.Y && (from.Y == chart.V.Min || from.Y == chart.V.Max)
                ? new Bounds2d(chart.U.Min, from.Y, chart.U.Max, from.Y) : chart;
            for (var i = (first + 1) % uses.Length; i != opposite; i = (i + 1) % uses.Length)
            {
                var edge = uses[i].Edge;
                var last = (i + 1) % uses.Length == opposite;
                if (!SurfaceParameterCurves.TryFollowFittedSplineTrim(surface, edge, rimChart, from, last ? to : null,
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
}
