// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Lsi3LocalSolver and its line normal-section guess in intersect/ray_tracer.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceGridRayQueries
{
    private static SurfaceGridRayHit<T>? FindSeededPatchHit<T>(SurfaceGridPatch<T> patch, int elementIndex,
        Line3d line, ParameterInterval interval, double maximumDistance, double tolerance,
        Func<SurfaceGridPatch<T>, Point2d, bool>? accept, double accuracy)
    {
        var rectangle = patch.ParameterBounds;
        var middle = rectangle.Midpoint;
        var useCorners = Math.Abs(patch.MidpointNormal.Dot(line.Direction)) < .4;
        Point3d estimate;
        if (line.TryIntersectPlane(patch.Midpoint, patch.MidpointDerivativeU, patch.MidpointDerivativeV,
                out var station, out var shift))
        {
            middle = new(middle.X + shift.X, middle.Y + shift.Y);
            estimate = line.Evaluate(station);
        }
        else
        {
            useCorners = true;
            estimate = default;
        }
        if (useCorners)
            estimate = line.Evaluate(line.ClosestParameterTo(patch.Midpoint));

        var box = patch.OrientedBounds.Expand(tolerance);
        if (box.IsValid && !box.Contains(estimate) &&
            (!box.TryGetLineCrossings(line.Origin, line.Direction, out var crossings, out _) || crossings == 0))
            return null;
        if (accuracy <= EffectiveZero / 10)
            accuracy = EffectiveZero * 100 * (1 + estimate.MaximumMagnitude);

        Span<Point2d> seeds = stackalloc Point2d[10];
        seeds[0] = double.IsFinite(middle.X) && double.IsFinite(middle.Y) ? middle : rectangle.Midpoint;
        var count = 1;
        if (useCorners)
        {
            var lo = rectangle.Min;
            var hi = rectangle.Max;
            seeds[count++] = lo;
            seeds[count++] = new(hi.X, lo.Y);
            seeds[count++] = new(lo.X, hi.Y);
            seeds[count++] = hi;
        }
        var initialCount = count;
        var best = maximumDistance;
        SurfaceGridRayHit<T>? result = null;
        for (var index = 0; index < count; index++)
        {
            var contact = patch.Surface.FindLineContactNear(line, interval, seeds[index], tolerance, accuracy, rectangle);
            if (contact is not { } hit)
                continue;
            var distance = Math.Max(0, hit.LineParameter);
            var uv = hit.SurfaceParameters;
            var roundoff = EffectiveZero * (1 + Math.Abs(hit.LineParameter));
            if (hit.LineParameter >= -EffectiveZero && interval.Contains(hit.LineParameter, roundoff) &&
                distance < best && rectangle.Contains(uv) && hit.Deviation <= Math.Max(tolerance, accuracy) &&
                (accept is null || accept(patch, uv)))
            {
                best = distance;
                result = new(patch.Owner, elementIndex, distance, uv, hit.Point, hit.Normal);
            }

            if (hit.Normal.TryNormalizeDirection(out var normal) && Math.Abs(normal.Dot(line.Direction)) > .5 ||
                !patch.NormalDirections.HasDirectionPerpendicularTo(line.Direction))
                break;
            if (index < initialCount && TryGetSecondRaySeed(patch.Surface, rectangle, line, interval, hit, out var next))
                seeds[count++] = next;
        }
        return result;
    }

    internal static bool TryGetSecondRaySeed(BSplineSurface surface, Bounds2d rectangle, Line3d line,
        ParameterInterval interval, LocalLineSurfaceContact hit, out Point2d seed)
    {
        seed = default;
        var uv = hit.SurfaceParameters;
        const SplineKnotSide left = SplineKnotSide.Left;
        if (!surface.TryEvaluateNormalSection(uv.X, uv.Y, line.Direction, out var section, left, left) ||
            Math.Abs(section.Normal.Dot(line.Direction)) >= Math.Sin(Math.PI / 9) ||
            Math.Abs(section.Curvature) < EffectiveZero)
            return false;

        var signedRadius = 1 / section.Curvature;
        var center = hit.Point.Along(section.Normal, signedRadius);
        if (!Frame3d.TryCreateFromStep(center, section.Tangent.Cross(section.Normal), section.Tangent, out var frame))
            return false;
        var circle = new Circle3d(frame, Math.Abs(signedRadius));
        var anchor = new Line3d(line.Evaluate(hit.LineParameter), line.Direction);
        Span<double> offsets = stackalloc double[2];
        if (!circle.TryIntersectProjectedLine(anchor, offsets, out var count, EffectiveZero) || count != 2)
            return false;

        var offset = Math.Abs(offsets[0]) >= Math.Abs(offsets[1]) ? offsets[0] : offsets[1];
        var delta = line.Direction.Scale(offset);
        var (_, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y, left, left);
        var next = new Point2d(uv.X + ProjectStep(du, delta), uv.Y + ProjectStep(dv, delta));
        if (!double.IsFinite(next.X) || !double.IsFinite(next.Y) ||
            !interval.Contains(hit.LineParameter + offset) && !rectangle.Contains(next))
            return false;
        seed = new(rectangle.U.Clamp(next.X), rectangle.V.Clamp(next.Y));
        return seed != uv;
    }

    private static double ProjectStep(Vector3d tangent, Vector3d delta) =>
        tangent.TryGetLengthAndDirection(out var length, out var unit) && length >= EffectiveZero
            ? unit.Dot(delta) / length
            : 0;
}
