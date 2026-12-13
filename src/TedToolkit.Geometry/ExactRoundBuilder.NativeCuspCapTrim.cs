// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ordinary dropped span on a Cone cap from
// topology/edgeuse/p3.rs and intersect/surface_drop_lib/p{2,3}.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    // A tangent-end rib supplies a held candidate on this same cap branch.
    // The face insertion's drop keeps the spatial rib clock and fits its UV
    // Hermite spans between the spatial spline's unique anchors.
    private static bool TryRetraceNativeCuspCapTrim(BSplineSurface cap, BSplineCurve rib, BSplineCurve seed,
        double fitTolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out BSplineCurve2d? trim)
    {
        trim = null;
        var anchors = new List<double>();
        foreach (var t in rib.Knots)
            if (anchors.Count == 0 || t != anchors[^1])
                anchors.Add(t);
        if (anchors.Count < 2 || anchors[0] != rib.DomainStart || anchors[^1] != rib.DomainEnd ||
            seed.DomainStart != rib.DomainStart || seed.DomainEnd != rib.DomainEnd)
            return false;

        var controls = new Point2d[3 * (anchors.Count - 1) + 1];
        var knots = new double[controls.Length + 4];
        knots.AsSpan(0, 4).Fill(anchors[0]);
        var previous = default(Point2d);
        var previousRate = default(Vector2d);
        for (var i = 0; i < anchors.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var t = anchors[i];
            var side = i + 1 == anchors.Count ? SplineKnotSide.Left : SplineKnotSide.Right;
            var source = rib.EvaluateJet(t, side);
            var guess = seed.Evaluate(t, side);
            if (!cap.TryDropPointFromSeed(source.Position, new(guess.X, guess.Y), out var foot,
                    SurfacePointDropMode.Normal, fitTolerance) || foot.Distance > fitTolerance)
                return false;
            var uv = foot.Parameters;
            var carrier = cap.EvaluateJet(uv.X, uv.Y);
            if (!cap.TryEvaluateNormalDerivatives(uv.X, uv.Y, out var normal))
                return false;
            var offset = source.Position.OffsetFrom(carrier.Position).Dot(normal.Normal);
            var u = carrier.DerivativeU.Add(normal.DerivativeU.Scale(offset));
            var v = carrier.DerivativeV.Add(normal.DerivativeV.Scale(offset));
            if (!new SurfaceTangentBasis3d(u, v).TryProject(source.FirstDerivative, out var rate))
                return false;
            if (i == 0)
            {
                controls[0] = uv;
            }
            else
            {
                var dt = t - anchors[i - 1];
                var p = 3 * i;
                controls[p - 2] = new(previous.X + previousRate.X * dt / 3, previous.Y + previousRate.Y * dt / 3);
                controls[p - 1] = new(uv.X - rate.X * dt / 3, uv.Y - rate.Y * dt / 3);
                controls[p] = uv;
                knots.AsSpan(p + 1, i + 1 == anchors.Count ? 4 : 3).Fill(t);
            }
            previous = uv;
            previousRate = rate;
        }
        trim = new(3, controls, knots);
        return true;
    }
}
