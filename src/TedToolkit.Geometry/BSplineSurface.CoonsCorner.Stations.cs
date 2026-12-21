// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts make_coons_patch_tangent_to_sides and the candidate screen in SolidCore.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static BSplineSurface ImproveCornerTangency(BSplineSurface patch, CornerPatchSide[] sides, double target,
        CancellationToken cancellationToken)
    {
        var frames = ReadCornerFrames(patch, sides, cancellationToken);
        var angles = ReadCornerAngles(patch, frames, cancellationToken, out var maximum);
        var held = new List<CornerStationAngle?[][]> { angles };
        var selected = patch;
        // Every refinement starts from the same bare patch.
        foreach (var spans in CoonsCornerRefinements)
        {
            if (maximum <= target)
                break;
            cancellationToken.ThrowIfCancellationRequested();
            var candidate = ProjectCornerSideRows(RefineCornerSpans(patch, spans), sides, useFaceSides: false);
            if (candidate is null)
                continue;
            var trial = ReadCornerAngles(candidate, frames, cancellationToken, out var trialMaximum);
            if (!held.TrueForAll(previous => CornerAnglesAreNoWorse(trial, previous)))
                continue;
            held.Add(trial);
            maximum = trialMaximum;
            selected = candidate;
        }
        return selected;
    }

    private static CornerStationFrame[][] ReadCornerFrames(BSplineSurface patch, CornerPatchSide[] sides,
        CancellationToken cancellationToken)
    {
        var frames = new CornerStationFrame[4][];
        for (var side = 0; side < sides.Length; side++)
        {
            if (sides[side].Trace is not { } trace)
            {
                frames[side] = [];
                continue;
            }
            var alongU = (side & 1) == 1;
            var knots = alongU ? patch.KnotsU : patch.KnotsV;
            var atStart = sides[alongU ? 0 : 1].Trace is not null;
            var atEnd = sides[alongU ? 2 : 3].Trace is not null;
            var shared = new SortedSet<double>();
            AddStations(knots.ToArray());
            foreach (var spans in CoonsCornerRefinements)
                AddStations(knots.ToArray().Concat(ReadCornerRefinementKnots(knots, spans)).Order().ToArray());

            var at = new List<CornerStationFrame>(shared.Count);
            foreach (var t in shared)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var uv = CornerSideSite(side, t);
                var point = patch.Evaluate(uv.X, uv.Y);
                var seed = trace.EvaluateUv(t);
                var direction = TryReadCornerFoot(trace.Surface, point, seed, out var foot, out _, cancellationToken) &&
                    TryReadCornerDirection(trace.Surface, foot, out var enclosed) ? enclosed : (RoundedVector3d?)null;
                at.Add(new(uv, direction));
            }
            frames[side] = at.ToArray();

            void AddStations(double[] breaks)
            {
                var unique = breaks.Distinct().ToArray();
                var first = double.PositiveInfinity;
                var last = 0d;
                if (unique.Length < 9)
                {
                    first = last = 1d / 32;
                    for (var j = 0; j <= 32; j++)
                        shared.Add(j / 32d);
                }
                else
                {
                    first = (unique[1] - unique[0]) / 4;
                    last = (unique[^1] - unique[^2]) / 4;
                    for (var j = 1; j < unique.Length; j++)
                    for (var k = 0; k < 4; k++)
                        shared.Add(unique[j - 1] + (unique[j] - unique[j - 1]) * (k / 4d));
                    shared.Add(1);
                }
                for (var exponent = 9; exponent <= 64; exponent++)
                {
                    var fraction = Math.Pow(2, -.25 * exponent);
                    if (atStart)
                        shared.Add(first * fraction);
                    if (atEnd)
                        shared.Add(1 - last * fraction);
                }
            }
        }
        return frames;
    }

    private static CornerStationAngle?[][] ReadCornerAngles(BSplineSurface patch, CornerStationFrame[][] frames,
        CancellationToken cancellationToken, out double maximum)
    {
        var angles = new CornerStationAngle?[4][];
        maximum = 0;
        for (var side = 0; side < frames.Length; side++)
        {
            var stations = frames[side];
            var results = new CornerStationAngle?[stations.Length];
            for (var i = 0; i < stations.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var station = stations[i];
                if (station.Direction is not { } neighbour || !TryReadCornerDirection(patch, station.Parameters, out var normal))
                    continue;
                var crossVector = normal.Cross(neighbour);
                var cross = crossVector.ScaledLength();
                var dot = normal.Dot(neighbour);
                var upper = Math.Min(Math.PI / 2, Math.BitIncrement(Math.Atan2(cross.High, Math.Max(0, Math.Max(dot.Low, -dot.High))) + 1e-14));
                var lower = Math.Max(0, Math.BitDecrement(Math.Atan2(cross.Low, dot.Magnitude) - 1e-14));
                if (!(double.IsFinite(lower) && double.IsFinite(upper) && upper - lower < Math.PI / 2))
                    continue;
                results[i] = new(lower, upper);
                var nominalCross = new Vector3d(Midpoint(crossVector.X), Midpoint(crossVector.Y), Midpoint(crossVector.Z));
                maximum = Math.Max(maximum, Math.Atan2(nominalCross.Length, Math.Abs(Midpoint(dot))));
            }
            angles[side] = results;
        }
        return angles;

        static double Midpoint(RoundedInterval value) => value.Low / 2 + value.High / 2;
    }

    private static bool CornerAnglesAreNoWorse(CornerStationAngle?[][] candidate, CornerStationAngle?[][] held)
    {
        var someSideRose = false;
        var candidateUpper = 0d;
        var heldLower = 0d;
        for (var side = 0; side < held.Length; side++)
        {
            var oldMax = default(CornerStationAngle);
            var newMax = default(CornerStationAngle);
            for (var i = 0; i < held[side].Length; i++)
            {
                if (held[side][i] is not { } a)
                    continue;
                if (candidate[side][i] is not { } b)
                    return false;
                oldMax = new(Math.Max(oldMax.Lower, a.Lower), Math.Max(oldMax.Upper, a.Upper));
                newMax = new(Math.Max(newMax.Lower, b.Lower), Math.Max(newMax.Upper, b.Upper));
            }
            if (!(newMax.Upper <= Math.BitDecrement(oldMax.Lower + CoonsCornerResolution)))
                return false;
            someSideRose |= newMax.Lower > oldMax.Upper;
            candidateUpper = Math.Max(candidateUpper, newMax.Upper);
            heldLower = Math.Max(heldLower, oldMax.Lower);
        }
        return !someSideRose || candidateUpper <= Math.BitDecrement(heldLower - CoonsCornerResolution);
    }

    private static double? ReadCornerSeamScreen(BSplineSurface patch, CornerPatchSide side, int sideIndex, double limit,
        CancellationToken cancellationToken)
    {
        var trace = side.Trace!;
        var maximum = 0d;
        var found = 0;
        return ReadPart(0, 1, 256) && ReadPart(0, 1d / 32, 128) && ReadPart(31d / 32, 1, 128) &&
            found >= 257 ? maximum : null;

        bool ReadPart(double from, double to, int intervals)
        {
            for (var i = 0; i <= intervals; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var t = double.Lerp(from, to, i / (double)intervals);
                var point = side.Original.Evaluate(t);
                if (!TryReadCornerFoot(patch, point, CornerSideSite(sideIndex, t), out _, out var first, cancellationToken) ||
                    !TryReadCornerFoot(trace.Surface, point, trace.EvaluateUv(t), out _, out var second, cancellationToken))
                    continue;
                var angle = Math.Atan2(first.Cross(second).Length, Math.Abs(first.Dot(second)));
                if (!(angle <= limit))
                    return false;
                maximum = Math.Max(maximum, angle);
                found++;
            }
            return true;
        }
    }

    private static bool TryReadCornerFoot(BSplineSurface surface, Point3d point, Point2d seed, out Point2d foot,
        out Vector3d normal, CancellationToken cancellationToken)
    {
        foot = default;
        normal = default;
        if (FindCornerFoot(surface, point, seed, cancellationToken) is not { } found)
            return false;
        foot = found;
        return surface.TryEvaluateNormal(foot.X, foot.Y, out normal, SplineKnotSide.Right, SplineKnotSide.Right);
    }

    // Corner-local normal equations and convergence from solidcore-kernel/src/blend/blend_corner/patch.rs::foot_on_surface.
    internal static Point2d? FindCornerFoot(BSplineSurface surface, Point3d point, Point2d seed,
        CancellationToken cancellationToken = default)
    {
        const double effectiveZero = 1e-12;
        const double machineEpsilon = 2.2204460492503131e-16;
        var domain = surface.ActiveSurfaceBounds;
        var lo = domain.Min;
        var hi = domain.Max;
        var foot = Clamp(seed);
        double? previousStep = null;
        for (var i = 0; i < 40; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (at, u, v) = surface.EvaluateWithDerivatives(foot.X, foot.Y, SplineKnotSide.Left, SplineKnotSide.Left);
            var residual = point.OffsetFrom(at);
            var a = u.Dot(u);
            var b = u.Dot(v);
            var c = v.Dot(v);
            var ru = u.Dot(residual);
            var rv = v.Dot(residual);
            var determinant = a * c - b * b;
            if (!(determinant > effectiveZero * a * c))
                return null;

            var du = (c * ru - b * rv) / determinant;
            var dv = (a * rv - b * ru) / determinant;
            // At a side where the distance decreases outwards, hold that parameter and solve along the other axis.
            var holdU = IsOutward(foot.X, ru, lo.X, hi.X);
            var holdV = IsOutward(foot.Y, rv, lo.Y, hi.Y);
            if (holdU)
            {
                du = 0;
                dv = holdV ? 0 : rv / c;
            }
            else if (holdV)
            {
                du = ru / a;
                dv = 0;
            }

            var free = new Point2d(foot.X + du, foot.Y + dv);
            if (!free.IsFinite)
                return null;
            var next = Clamp(free);
            if (next == foot)
                return foot;

            // Evaluation rounding on small, translated surfaces can stall parameter convergence. A small
            // residual bounds the spatial foot error and prevents early exit for off-surface queries with small steps.
            var step = u.Scale(du).Add(v.Scale(dv)).Length;
            var floor = 64 * machineEpsilon * Math.Max(point.MaximumMagnitude, at.MaximumMagnitude);
            var uncut = next == free;
            if (uncut && residual.Length <= floor && step <= floor && previousStep is { } previous && step >= .5 * previous)
                return foot;

            foot = next;
            if (uncut && Math.Abs(du) + Math.Abs(dv) <= 4 * effectiveZero * (1 + Math.Abs(foot.X) + Math.Abs(foot.Y)))
                return foot;
            previousStep = uncut ? step : null;
        }
        return null;

        Point2d Clamp(Point2d uv) => new(Math.Clamp(uv.X, lo.X, hi.X), Math.Clamp(uv.Y, lo.Y, hi.Y));

        static bool IsOutward(double value, double gradient, double min, double max) =>
            value <= min && gradient < 0 || value >= max && gradient > 0;
    }

    private static bool TryReadCornerDirection(BSplineSurface surface, Point2d uv, out RoundedVector3d direction)
    {
        direction = default;
        if (!SurfaceCertification.TryReadGapSurfaceJet(surface, uv.X, uv.Y, 1, out var jet))
            return false;
        direction = jet.U.Cross(jet.V);
        return direction.ScaledLength().Low > 0;
    }

    private static Point2d CornerSideSite(int side, double parameter) => side switch
    {
        0 => new(0, parameter),
        1 => new(parameter, 0),
        2 => new(1, parameter),
        _ => new(parameter, 1),
    };

    private readonly record struct CornerStationFrame(Point2d Parameters, RoundedVector3d? Direction);
    private readonly record struct CornerStationAngle(double Lower, double Upper);
}
