// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/assembly.rs::onto_seam and topology/face/p1.rs::imported_trim_shift.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    // The use endpoints are held for the pass. A use beside the seam can be clamped only
    // by the amount that it already misses the adjacent endpoint, modulo the U period.
    private static void ConstrainNativeStepSeamRounding(Bounds2d chart,
        ReadOnlySpan<SurfaceParameterEdgeUse> uses, ICurve2d[] curves)
    {
        if (curves.Length < 2)
            return;
        var u = chart.U;
        var period = u.Length;
        var round = 1e-9 * period;
        var starts = new double[curves.Length];
        var ends = new double[curves.Length];
        for (var i = 0; i < curves.Length; i++)
        {
            starts[i] = SurfaceParameterCurves.TrackUseEnd(curves[i], uses[i].Edge.IsReversed, end: false).X;
            ends[i] = SurfaceParameterCurves.TrackUseEnd(curves[i], uses[i].Edge.IsReversed, end: true).X;
        }
        for (var i = 0; i < curves.Length; i++)
        {
            if (curves[i] is not BSplineCurve2d spline)
                continue;
            var before = ends[(i + ends.Length - 1) % ends.Length];
            var after = starts[(i + 1) % starts.Length];
            var miss = Math.Max(OnLine(before) ? Apart(starts[i], before) : 0, OnLine(after) ? Apart(ends[i], after) : 0);
            var past = 0d;
            foreach (var point in spline.ControlPoints)
                past = Math.Max(Math.Max(past, u.Min - point.X), point.X - u.Max);
            if (!(past > round && past <= miss))
                continue;
            var controls = spline.ControlPoints.ToArray();
            for (var j = 0; j < controls.Length; j++)
                controls[j] = new(u.Clamp(controls[j].X), controls[j].Y);
            curves[i] = new BSplineCurve2d(spline.Degree, controls, spline.Knots);
        }

        bool OnLine(double x) => Math.Abs(x - u.Min) <= round || Math.Abs(x - u.Max) <= round;

        double Apart(double a, double b)
        {
            var offset = PeriodicParameterMath.PositiveRemainder(a - b, period);
            return Math.Min(offset, period - offset);
        }
    }

    // This path completes cuts already represented by whole trim curves in the source loop.
    // Each use can move by an integer period while keeping its edge, sense and source clock.
    internal static bool TryCompleteNativeStepSplineLoop(PeriodicSplineSurface3d surface, LoopRecord loop,
        out LoopRecord completed, out FaceDomainRecord? completedDomain)
    {
        completed = loop;
        completedDomain = null;
        var u = surface.DomainU;
        var v = surface.DomainV;
        var round = 1e-9 * u.Length;
        var trims = loop.Trims.ToBuilder();
        var changed = false;
        var occupied = Bounds2d.Empty;
        for (var i = 0; i < trims.Count; i++)
        {
            if (trims[i].ParameterCurve is not SplineCurve2dRecord uv)
                return false;
            var curve = (BSplineCurve2d)UvCurveConverter.ToKernel(uv);
            if (!curve.EmbeddedCurve.TryToBSplineCurve(out var spatial))
                return false;
            var interval = new ParameterInterval(spatial.DomainStart, spatial.DomainEnd);
            var extent = spatial.GetEdgeExtremumBounds(interval, includeNativeKnots: true);
            var shift = 0d;
            if (extent.Min.X < u.Min - round || extent.Max.X > u.Max + round)
            {
                shift = Math.Floor((extent.Min.X - u.Min) / u.Length + 1e-9) * u.Length;
                if (extent.Min.X - shift < u.Min - round || extent.Max.X - shift > u.Max + round)
                    return false;
                var controls = uv.Controls.ToBuilder();
                for (var j = 0; j < controls.Count; j++)
                    controls[j] = controls[j] with { X = controls[j].X - shift };
                trims[i] = trims[i] with { ParameterCurve = uv with { Controls = controls.MoveToImmutable() } };
                changed = true;
            }
            var controlBox = spatial.GetEdgeControlBounds(interval);
            occupied = occupied.Include(new(u.Clamp(controlBox.Min.X - shift), v.Clamp(controlBox.Min.Y)));
            occupied = occupied.Include(new(u.Clamp(controlBox.Max.X - shift), v.Clamp(controlBox.Max.Y)));
        }

        if (changed)
        {
            completed = loop with { Trims = trims.MoveToImmutable() };
            completedDomain = new(occupied.U.Min, occupied.V.Min, occupied.U.Max, occupied.V.Max);
        }
        return true;
    }
}
