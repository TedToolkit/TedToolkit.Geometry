// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the constant-radius circular section and two-rail skin in
// blend/fillet_standard_solver/p1.rs::create_surface_from_curves and
// blend/fillet_solver/p4.rs::c5_undo_reversal.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryFitNativeCuspTransitionSkin(RebuiltRoundRails rails, double radius, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out BSplineSurface? transition)
    {
        transition = null;
        if (!(radius > tolerance && tolerance > 0) ||
            !rails.Centerline.Knots.SequenceEqual(rails.FirstRail.Knots) ||
            !rails.Centerline.Knots.SequenceEqual(rails.SecondRail.Knots))
            return false;
        var clock = new List<double>();
        foreach (var parameter in rails.Centerline.Knots)
            if (clock.Count == 0 || parameter != clock[^1])
                clock.Add(parameter);
        if (clock.Count < 4)
            return false;

        var sections = new BSplineCurve[clock.Count];
        for (var i = 0; i < sections.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var at = clock[i];
            var o = rails.Centerline.Evaluate(at);
            var a = rails.FirstRail.Evaluate(at);
            var b = rails.SecondRail.Evaluate(at);
            if (a.OffsetFrom(b).Length < tolerance)
            {
                sections[i] = new(2, [a, a, a], [0, 0, 0, 1, 1, 1]);
                continue;
            }

            var x = a.OffsetFrom(o);
            var y = b.OffsetFrom(o);
            var r1 = x.Length;
            var r2 = y.Length;
            if (r1 < NativeCuspTraceZero || r2 < NativeCuspTraceZero ||
                Math.Abs(r1 - r2) > r1 / 10 || Math.Abs(r1 - r2) >= 4 * tolerance ||
                !x.TryNormalizeDirection(out var unitX) || !y.TryNormalizeDirection(out var unitY) ||
                !unitX.Cross(unitY).TryNormalizeDirection(out var normal))
                return false;
            var sectionY = normal.Cross(unitX);
            var sectionX = sectionY.Cross(normal);
            if (!Frame3d.TryCreateFromStep(o, normal, sectionX, out var frame))
                return false;
            var angle = unitX.AngleTo(unitY);
            // The retained branch has one quadratic span per section, with the
            // tangent contact above promoted to that degree before skinning.
            if (!(angle >= 1e-6 && angle <= Math.PI / 2 + NativeCuspTraceZero))
                return false;
            var half = angle * .5;
            var weight = Math.Cos(half);
            var middle = o.Along(frame.XAxis, r1).Along(frame.YAxis, r1 * Math.Tan(half));
            sections[i] = new(2, [a, middle, b], [0, 0, 0, 1, 1, 1], [1, weight, 1]);
        }

        var stations = System.Runtime.InteropServices.CollectionsMarshal.AsSpan(clock);
        var fitted = BSplineSurface.FitNativeCuspSkinBeforeReduction(sections, stations, rails.FirstRail, rails.SecondRail);
        var reduced = fitted.ReduceNativeCuspSkin(rails.FirstRail.Knots, tolerance);
        transition = reduced.SwapUV().ReverseV();
        return true;
    }
}
