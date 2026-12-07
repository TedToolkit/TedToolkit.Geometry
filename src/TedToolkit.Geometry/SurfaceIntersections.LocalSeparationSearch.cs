// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the local-field route in ssi/src/{intersect,trace2d,taylor}.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SplinePairSection
    {
        private const double LocalGrowth = 1d / 24;
        private static readonly Bounds2d LocalWindow = new(-LocalGrowth, -LocalGrowth, 1 + LocalGrowth, 1 + LocalGrowth);
        private static readonly Point2d[] LocalRaySeeds = [new(.5, .5), new(0, 0), new(0, 1), new(1, 0), new(1, 1)];

        private bool TryResolveLocalSeparation(BezierSectionPatch a, BezierSectionPatch b, double resolution,
            double roundoff, CancellationToken cancellationToken)
        {
            if (!TryReadTraceJet(a.Surface, UnitSquare.Midpoint, allowContinuation: false, out var center))
                return false;
            var direction = center.Normal;
            var ray = new Line3d(center.Point, direction);
            SplineCellLineHit? start = null;
            foreach (var seed in LocalRaySeeds)
                if (TryIntersectContinuedCell(b.Surface, ray, seed, 0, out var hit))
                {
                    start = hit;
                    break;
                }
            if (start is not { } initial ||
                !TryCertifySplineSeparationField(a.Surface, b.Surface, LocalWindow, direction, initial.Parameters,
                    initial.LineParameter, 6, out var field, includeTargetCell: true))
                return false;

            var fieldSpan = LocalWindow.Width;
            var activeRange = new ParameterInterval(LocalGrowth / fieldSpan, (1 + LocalGrowth) / fieldSpan);
            var separation = field.Series.Distance;
            var active = separation.Restrict(activeRange, activeRange);
            var (min, max) = active.CoefficientBounds;
            if (min > field.DistanceError || max < -field.DistanceError)
                return true;
            if (TryTraceLocalSweep(a, b, field, active, UnitSquare, direction, roundoff, cancellationToken))
                return true;
            if (TryTraceLocalValley(a, b, field, direction, resolution, roundoff, cancellationToken))
                return true;

            var scale = Math.Max(separation.MaximumAbsoluteCoefficient, field.DistanceError);
            if (!(scale > 0))
                return false;
            var kind = separation.ClassifyCriticalPoint(out var critical, scale);
            if (kind == BernsteinCriticalPointKind.Saddle)
                return TryTraceLocalSaddle(a, b, field, active, critical, direction, resolution, roundoff, cancellationToken);
            var sign = kind switch { BernsteinCriticalPointKind.Minimum => 1, BernsteinCriticalPointKind.Maximum => -1, _ => 0 };
            if (sign == 0)
                return false;
            var curvature = LowerCurvature(separation, sign) / (fieldSpan * fieldSpan) - 2 * field.HessianError;
            if (!(curvature > 0))
                return false;

            var q = new Point2d(LocalWindow.U.Evaluate(critical.Parameters.X), LocalWindow.V.Evaluate(critical.Parameters.Y));
            if (!TryPolishStationary(a.Surface, b.Surface, field.Series, direction, q, cancellationToken, out q, out var refined))
                return false;
            var gradient = refined.Gradient.Length;
            var errorRadius = gradient / curvature;
            var room = Math.Min(Math.Min(q.X - LocalWindow.Min.X, LocalWindow.Max.X - q.X),
                Math.Min(q.Y - LocalWindow.Min.Y, LocalWindow.Max.Y - q.Y));
            if (!(errorRadius < room))
                return false;

            // Strong convexity bounds the value at the stationary point and the extent of any remaining zero set.
            var low = sign * refined.Hit.LineParameter - gradient * errorRadius / 2 - roundoff;
            if (low > 0)
                return true;
            var reach = errorRadius + Math.Sqrt(-2 * low / curvature);
            if (!UnitSquare.Contains(q, reach))
                return true;
            if (!(reach <= room && Math.Abs(refined.Hit.LineParameter) <= tolerance / 4))
                return false;

            var speed = double.Hypot(ReadDerivative(a, true).Size, ReadDerivative(a, false).Size);
            if (!(reach * speed <= resolution))
                return false;
            var uv = UnitSquare.Clamp(q);
            var p = a.Surface.Evaluate(uv.X, uv.Y);
            if (!TryIntersectContinuedCell(b.Surface, new(p, direction), refined.Hit.Parameters, refined.Hit.LineParameter, out var placed) ||
                !UnitSquare.Contains(placed.Parameters, 1e-10) || Math.Abs(placed.LineParameter) > tolerance / 4)
                return false;
            var st = UnitSquare.Clamp(placed.Parameters);
            var lifted = b.Surface.Evaluate(st.X, st.Y);
            if (lifted.OffsetFrom(p).Length > tolerance / 4)
                return false;
            _contactCandidates.Add(new(a.ToInput(uv), b.ToInput(st)));
            return true;
        }

        private static double LowerCurvature(BernsteinSurfacePolynomial p, int sign)
        {
            var u = p.Differentiate(SurfaceParameterAxis.U);
            var v = p.Differentiate(SurfaceParameterAxis.V);
            var a = SignedMinimum(u.Differentiate(SurfaceParameterAxis.U).CoefficientBounds);
            var b = SignedMinimum(v.Differentiate(SurfaceParameterAxis.V).CoefficientBounds);
            var mix = u.Differentiate(SurfaceParameterAxis.V).MaximumAbsoluteCoefficient;
            return .5 * (a + b - double.Hypot(a - b, 2 * mix));

            double SignedMinimum((double Minimum, double Maximum) band) => sign > 0 ? band.Minimum : -band.Maximum;
        }

        private static bool TryPolishStationary(BSplineSurface a, BSplineSurface b, SplineSeparationSeries series,
            Vector3d direction, Point2d start, CancellationToken cancellationToken, out Point2d site, out DirectionalStationary result)
        {
            site = start;
            result = default;
            var s = Math.Clamp((site.X - LocalWindow.Min.X) / LocalWindow.Width, 0, 1);
            var t = Math.Clamp((site.Y - LocalWindow.Min.Y) / LocalWindow.Height, 0, 1);
            var seed = new Point2d(series.SecondU.Evaluate(s, t), series.SecondV.Evaluate(s, t));
            var distance = series.Distance.Evaluate(s, t);
            var best = double.PositiveInfinity;
            for (var i = 0; i <= 8; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!TryReadDirectionalStationary(a, b, direction, start, seed, distance, out var current))
                    break;
                if (!(current.Gradient.Length < best))
                    break;
                (best, site, result) = (current.Gradient.Length, start, current);
                var (x, xy, y) = current.Hessian;
                var determinant = x * y - xy * xy;
                if (determinant == 0)
                    break;
                var ds = (y * current.Gradient.X - xy * current.Gradient.Y) / determinant;
                var dt = (x * current.Gradient.Y - xy * current.Gradient.X) / determinant;
                var next = new Point2d(start.X - ds, start.Y - dt);
                if (next == start || !LocalWindow.Contains(next))
                    break;
                (start, seed, distance) = (next, current.Hit.Parameters, current.Hit.LineParameter);
            }
            return double.IsFinite(best);
        }

        private static bool TryReadDirectionalStationary(BSplineSurface a, BSplineSurface b, Vector3d direction,
            Point2d from, Point2d seed, double distance, out DirectionalStationary result)
        {
            result = default;
            Span<Vector3d> left = stackalloc Vector3d[5];
            Span<Vector3d> right = stackalloc Vector3d[5];
            var point = a.EvaluateContinuedEndSpans(from.X, from.Y, 2, left, SplineKnotSide.Right, SplineKnotSide.Right);
            if (!TryIntersectContinuedCell(b, new(point, direction), seed, distance, out var hit))
                return false;
            b.EvaluateContinuedEndSpans(hit.Parameters.X, hit.Parameters.Y, 2, right, SplineKnotSide.Right, SplineKnotSide.Right);
            Span<Vector3d> inverse = stackalloc Vector3d[3];
            if (!TryReadDirectionalInverse(right[2], right[0], direction, inverse))
                return false;
            var ds = Apply(inverse, left[2]);
            var dt = Apply(inverse, left[0]);
            var ss = inverse[2].Dot(left[4].Subtract(Curvature(right, ds, ds)));
            var st = inverse[2].Dot(left[3].Subtract(Curvature(right, ds, dt)));
            var tt = inverse[2].Dot(left[1].Subtract(Curvature(right, dt, dt)));
            if (!ds.IsFinite || !dt.IsFinite || !(double.IsFinite(ss) && double.IsFinite(st) && double.IsFinite(tt)))
                return false;
            result = new(hit, new(ds.Z, dt.Z), (ss, st, tt));
            return true;

            static Vector3d Apply(ReadOnlySpan<Vector3d> inverse, Vector3d v) =>
                new(inverse[0].Dot(v), inverse[1].Dot(v), inverse[2].Dot(v));

            static Vector3d Curvature(ReadOnlySpan<Vector3d> jets, Vector3d s, Vector3d t) =>
                jets[4].Scale(s.X * t.X).Add(jets[3].Scale(s.X * t.Y + s.Y * t.X)).Add(jets[1].Scale(s.Y * t.Y));
        }

        private readonly record struct DirectionalStationary(SplineCellLineHit Hit, Vector2d Gradient, (double U, double UV, double V) Hessian);
    }
}
