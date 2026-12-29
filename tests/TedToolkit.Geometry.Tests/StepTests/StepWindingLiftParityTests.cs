// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-step/src/assembly.rs::{raise_edges, cover_edge} on the retained STEP uses.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

// Historical receipts used the 17 fallback stations. The public lift
// query measures the same carriers independently of the reader's choice.
internal static class StepWindingLiftParityTests
{
    internal readonly record struct Witness(double Stations, double Target, double LargestStation, int Accepted, double AtFileAllowance);

    internal static Witness Inspect(BrepEdge edge, BSplineSurface support, double uncertainty, params TrimRecord[] uses)
    {
        var chart = new PeriodicSplineSurface3d(support);
        var cap = Math.Min(1d, 1000 * uncertainty);
        var stations = uncertainty;
        var target = uncertainty;
        var guideAllowance = Math.Min(uncertainty, .001);
        var atFileAllowance = uncertainty;
        var largest = 0d;
        var accepted = 0;
        foreach (var use in uses)
        {
            var trace = UvCurveConverter.ToKernel((UvCurveRecord)use.ParameterCurve!);
            if (trace is not ICurve3d guide || use.Edge != uses[0].Edge ||
                use.ParameterInterval is { } custom && new ParameterInterval(custom.Start, custom.End) != edge.Interval)
                throw new InvalidOperationException("This witness requires UV splines on one model edge clock.");

            // Reversed is a loop traversal flag. A use on the other side
            // of the seam has a second UV curve on the SAME increasing clock.
            var gap = 0d;
            for (var i = 0; i <= 16; i++)
            {
                var t = i == 16 ? edge.Interval.Max : edge.Interval.Min + edge.Interval.Length * (i / 16d);
                var uv = trace.Evaluate(t);
                var at = chart.WrapParameters(uv.X, uv.Y);
                if (!support.ActiveSurfaceBounds.Contains(at))
                    throw new InvalidOperationException($"Sample {i} leaves the natural chart.");
                var foot = support.Evaluate(at.X, at.Y);
                gap = Math.Max(gap, edge.Curve.Evaluate(t).OffsetFrom(foot).Length);
            }
            stations = Math.Max(stations, SampledReach(stations, gap));
            largest = Math.Max(largest, gap);

            // assembly.rs seats the two copies before measuring either.
            // Keep the original E93 question at the file allowance as an
            // independent diagnostic. It cannot drive a later use.
            var held = Math.Min(guideAllowance, target);
            var next = Cover(held, target, out var certified);
            var atFile = held == uncertainty && target == atFileAllowance
                ? next : Cover(uncertainty, atFileAllowance, out _);
            atFileAllowance = Math.Max(atFileAllowance, atFile);
            if (certified)
                accepted++;
            guideAllowance = Math.Max(guideAllowance, next);
            target = Math.Max(target, next);

            double Cover(double floor, double current, out bool acceptedBound)
            {
                var enclosed = edge.Curve.TryBoundLiftGap(guide, support, out var bound, edge.Interval, .01 * floor, .5 * floor);
                acceptedBound = enclosed && 2 * bound <= cap;
                if (!acceptedBound)
                    return SampledReach(current, gap);
                if (!(bound >= gap - 1e-12))
                    throw new InvalidOperationException("The certificate missed a station.");
                return 2 * bound;
            }
        }
        return new(stations, target, largest, accepted, atFileAllowance);

        static double SampledReach(double current, double gap) => (gap <= .5 * current || 3 * gap > 1 ? 1.5 : 3) * gap;
    }

    internal static Witness SharedRim(BrepEdge edge, BSplineSurface wall, TrimRecord wallUse,
        BSplineSurface plane, TrimRecord planeUse, double uncertainty)
    {
        var onWall = Inspect(edge, wall, uncertainty, wallUse);
        var onCap = Inspect(edge, plane, uncertainty, planeUse);
        return new(Math.Max(onWall.Stations, onCap.Stations), Math.Max(onWall.Target, onCap.Target),
            Math.Max(onWall.LargestStation, onCap.LargestStation), onWall.Accepted + onCap.Accepted,
            Math.Max(onWall.AtFileAllowance, onCap.AtFileAllowance));
    }
}
