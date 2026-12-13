// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the constant-radius path of blend/fillet_intersector.rs::{flush_curve,equalise_spans,build_flush_geometry}.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct NativeCuspRailStation(Point2d Uv, Vector2d Derivative);

    private readonly record struct NativeCuspOffsetStation(double Parameter, Point3d Center, Vector3d Derivative,
        NativeCuspRailStation FirstRail, NativeCuspRailStation SecondRail, double NormalAngle = 0);

    // The input is the accepted, ordered offset-surface trace. The original trace clock
    // is carried by each station. Zero-offset supports keep the same station UV charts.
    // The section solver computes the native half-span through station and its derivatives.
    // This stage precedes skinning and the front end's face and edge replacement.
    private static bool TryFlushNativeCuspRolloverTrace(List<NativeCuspOffsetStation> stations,
        ISurface3d first, ISurface3d second,
        Func<NativeCuspOffsetStation, NativeCuspOffsetStation, NativeCuspOffsetStation?> solveMidpoint,
        CancellationToken cancellationToken, [NotNullWhen(true)] out RebuiltRoundRails? rails,
        NativeCuspOffsetCarrier firstStart = default, NativeCuspOffsetCarrier secondStart = default)
    {
        rails = null;
        if (stations.Count < 2)
            return false;

        var retained = new List<NativeCuspOffsetStation>(stations);
        if (retained.Count > 2 &&
            (retained[^2].Parameter - retained[^3].Parameter) / (retained[^1].Parameter - retained[^2].Parameter) > 10)
            retained.RemoveAt(retained.Count - 2);

        var originalCount = retained.Count;
        var done = false;
        while (!done && retained.Count <= 3d * originalCount)
        {
            done = true;
            for (var i = 0; i + 1 < retained.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = retained[i];
                var b = retained[i + 1];
                var span = b.Parameter - a.Parameter;
                if (!(span > 0 && double.IsFinite(span)))
                    return false;
                var split = i > 0 && span / (a.Parameter - retained[i - 1].Parameter) > 2.8 ||
                    i + 2 < retained.Count && span / (retained[i + 2].Parameter - b.Parameter) > 2.8;
                if (!split)
                    continue;
                if (solveMidpoint(a, b) is not { } mid)
                    return false;
                var parameter = (1 - .5) * a.Parameter + .5 * b.Parameter;
                if (!(a.Parameter < parameter && parameter < b.Parameter))
                    return false;
                retained.Insert(i + 1, mid with { Parameter = parameter });
                done = false;
                i++;
            }
        }

        const int degree = 3;
        var controlCount = 3 * retained.Count - 2;
        var positions = new Point3d[controlCount];
        var firstRail = new Point3d[controlCount];
        var secondRail = new Point3d[controlCount];
        var firstUv = new Point2d[controlCount];
        var secondUv = new Point2d[controlCount];
        var knots = new double[controlCount + degree + 1];
        knots.AsSpan(0, 4).Fill(retained[0].Parameter);
        for (var i = 1; i + 1 < retained.Count; i++)
            knots.AsSpan(3 * i + 1, 3).Fill(retained[i].Parameter);
        knots.AsSpan(controlCount, 4).Fill(retained[^1].Parameter);

        for (var i = 0; i + 1 < retained.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = retained[i];
            var b = retained[i + 1];
            var span = b.Parameter - a.Parameter;
            var index = i * 3;
            var forward = a.Derivative.Scale(span);
            var backward = b.Derivative.Scale(span);
            if (i == 0)
                positions[0] = a.Center;
            positions[index + 1] = new(a.Center.X + forward.X / 3, a.Center.Y + forward.Y / 3, a.Center.Z + forward.Z / 3);
            positions[index + 2] = new(b.Center.X - backward.X / 3, b.Center.Y - backward.Y / 3, b.Center.Z - backward.Z / 3);
            positions[index + 3] = b.Center;
            BuildRail(first, a.FirstRail, b.FirstRail, span, index, firstUv, firstRail, firstStart);
            BuildRail(second, a.SecondRail, b.SecondRail, span, index, secondUv, secondRail, secondStart);
        }

        rails = new(new(degree, positions, knots), new(degree, firstRail, knots), new(degree, secondRail, knots),
            new(degree, firstUv, knots), new(degree, secondUv, knots));
        return true;

        static void BuildRail(ISurface3d carrier, NativeCuspRailStation a, NativeCuspRailStation b,
            double span, int index, Point2d[] uv, Point3d[] spatial, NativeCuspOffsetCarrier startCarrier)
        {
            var forward = new Vector2d(a.Derivative.X * span, a.Derivative.Y * span);
            var backward = new Vector2d(b.Derivative.X * span, b.Derivative.Y * span);
            var (start, su, sv) = index == 0 && TryEvaluatePreparedCuspBoundary(startCarrier, a.Uv, out var held)
                ? (held.Position, held.DerivativeU, held.DerivativeV)
                : carrier.EvaluateWithDerivatives(a.Uv.X, a.Uv.Y);
            var (end, eu, ev) = carrier.EvaluateWithDerivatives(b.Uv.X, b.Uv.Y);
            var tangentStart = su.Scale(forward.X).Add(sv.Scale(forward.Y));
            var tangentEnd = eu.Scale(backward.X).Add(ev.Scale(backward.Y));
            if (index == 0)
            {
                uv[0] = a.Uv;
                spatial[0] = start;
            }
            uv[index + 1] = new(a.Uv.X + forward.X / 3, a.Uv.Y + forward.Y / 3);
            uv[index + 2] = new(b.Uv.X - backward.X / 3, b.Uv.Y - backward.Y / 3);
            uv[index + 3] = b.Uv;
            spatial[index + 1] = new(start.X + tangentStart.X / 3, start.Y + tangentStart.Y / 3, start.Z + tangentStart.Z / 3);
            spatial[index + 2] = new(end.X - tangentEnd.X / 3, end.Y - tangentEnd.Y / 3, end.Z - tangentEnd.Z / 3);
            spatial[index + 3] = end;
        }
    }
}
