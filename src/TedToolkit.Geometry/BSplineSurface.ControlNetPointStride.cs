// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tangent-plane stride in surface/surface_point_solve/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal (Point2d Parameters, double Score)? ReadPointSeedStride(Point3d target, Point2d seed, Bounds2d bounds,
        SurfacePointQuery mode = SurfacePointQuery.Closest)
    {
        var scale = GetDropScale(target);
        var result = ReadPointSeedStride(target, seed, bounds, mode, scale, out _);
        return result is { } station ? (station.Parameters, station.Score * scale) : null;
    }

    private (Point2d Parameters, double Score)? ReadPointSeedStride(Point3d target, Point2d seed, Bounds2d bounds,
        SurfacePointQuery mode, double scale, out double initialScore)
    {
        initialScore = double.PositiveInfinity;
        if (!TryRead(seed, out var initial))
            return null;
        initialScore = Objective(initial);
        if (!PlanarGeometry.TryDecomposeVector(initial.U, initial.V, initial.Gap.Scale(-1), out var stride))
            return null;

        var first = bounds.Clamp(new(seed.X + stride.X, seed.Y + stride.Y));
        if (!TryRead(first, out var at))
            return null;
        var score = Objective(at);
        if (stride.Length > .1 * double.Hypot(bounds.Width, bounds.Height) &&
            PlanarGeometry.TryDecomposeVector(at.U, at.V, at.Gap.Scale(-1), out var correction))
        {
            var next = bounds.Clamp(new(first.X + correction.X, first.Y + correction.Y));
            if (next != first && TryRead(next, out var improved))
            {
                var nextScore = Objective(improved);
                if (nextScore < score)
                    return (next, nextScore);
            }
        }
        return (first, score);

        bool TryRead(Point2d parameters, out (Vector3d Gap, Vector3d U, Vector3d V) jet)
        {
            jet = default;
            try
            {
                var (point, u, v) = EvaluateWithDerivatives(parameters.X, parameters.Y);
                jet = (point.OffsetFrom(target).Divide(scale), u.Divide(scale), v.Divide(scale));
                return jet.Gap.IsFinite && jet.U.IsFinite && jet.V.IsFinite;
            }
            catch (ArithmeticException)
            {
                return false;
            }
        }

        double Objective((Vector3d Gap, Vector3d U, Vector3d V) jet) => mode switch
        {
            SurfacePointQuery.Farthest => -jet.Gap.Length,
            SurfacePointQuery.Normal => Math.Abs(jet.Gap.Dot(UnitOrVertical(jet.U))) +
                Math.Abs(jet.Gap.Dot(UnitOrVertical(jet.V))),
            _ => jet.Gap.Length,
        };

        static Vector3d UnitOrVertical(Vector3d tangent) =>
            tangent.TryNormalizeDirection(out var unit) ? unit : new(0, 0, 1);
    }
}
