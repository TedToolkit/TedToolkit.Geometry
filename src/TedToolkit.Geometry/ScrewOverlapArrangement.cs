// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the translated-section arrangement in solidcore/src/sweep/screw/overlap.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

internal enum ScrewArcExposure
{
    Outside,
    Inside,
    SameSide,
    OppositeSide,
}

internal sealed partial class ScrewOverlapArrangement
{
    private const int NewtonSteps = 8;
    private const double Parallel = 1e-9;
    private readonly double _pitch;
    private readonly double _tolerance;

    internal sealed record Arc(int Curve, ParameterInterval Parameters, Point2d Start, Point2d End, ImmutableArray<ScrewArcExposure> Against);

    private readonly record struct Coincidence(int Curve, int Copy, ParameterInterval Domain, int Other, double OtherStart, double OtherEnd);

    private ScrewOverlapArrangement(int reach, double pitch, double tolerance, ImmutableArray<Arc> arcs)
    {
        Reach = reach;
        _pitch = pitch;
        _tolerance = tolerance;
        Arcs = arcs;
    }

    internal int Reach { get; }
    internal ImmutableArray<Arc> Arcs { get; }

    internal ScrewArcExposure ClassifyArc(int arc, int copy) => copy == 0 || copy < -Reach || copy > Reach
        ? ScrewArcExposure.Outside
        : Arcs[arc].Against[copy + Reach];

    internal static ScrewOverlapArrangement? Create(BSplineCurve[] profile, Point3d origin, Vector3d axis, Vector3d radial,
        double pitch, double turns, double tolerance, CancellationToken token = default)
    {
        if (profile.Length == 0)
            throw new ArgumentException("A screw section must contain at least one curve.", nameof(profile));
        if (!(Math.Abs(pitch) > 0 && double.IsFinite(pitch)))
            throw new ArgumentOutOfRangeException(nameof(pitch));
        if (!(turns >= 0 && turns <= 200))
            throw new ArgumentOutOfRangeException(nameof(turns));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        token.ThrowIfCancellationRequested();
        var projected = Array.ConvertAll(profile, curve => MapCurve(curve, point =>
        {
            var delta = point.OffsetFrom(origin);
            return new(delta.Dot(axis), delta.Dot(radial), 0);
        }));
        var bounds = Array.ConvertAll(projected, curve => ReadBounds(curve));
        var minimum = bounds.Min(box => box.Min.X);
        var maximum = bounds.Max(box => box.Max.X);
        var limit = (int)Math.Min(Math.Floor((maximum - minimum + tolerance) / Math.Abs(pitch)), Math.Floor(turns));
        if (limit < 1)
            return null;
        for (var i = 0; i < projected.Length; i++)
        {
            var first = projected[i];
            var next = projected[(i + 1) % projected.Length];
            if (first.Evaluate(first.DomainEnd).OffsetFrom(next.Evaluate(next.DomainStart)).Length > tolerance)
                throw new ArgumentException("Meeting screw turns require one closed section with curves in traversal order.");
        }

        var cuts = Array.ConvertAll(projected, _ => new List<double>());
        var coincidences = new List<Coincidence>();
        var reach = 0;
        for (var copy = 1; copy <= limit; copy++)
        {
            var shift = copy * pitch;
            for (var movedIndex = 0; movedIndex < projected.Length; movedIndex++)
            {
                token.ThrowIfCancellationRequested();
                var moved = MapCurve(projected[movedIndex], point => new(point.X + shift, point.Y, point.Z));
                var movedBounds = ReadBounds(moved).Expand(tolerance);
                for (var i = 0; i < projected.Length; i++)
                {
                    if (!bounds[i].TryIntersect(movedBounds, out _))
                        continue;
                    var intersections = projected[i].IntersectCurve(moved, tolerance);
                    foreach (var hit in intersections.Points)
                    {
                        var (a, b) = Polish(projected[i], moved, hit, tolerance);
                        cuts[i].Add(a);
                        cuts[movedIndex].Add(b);
                        reach = copy;
                    }
                    foreach (var overlap in intersections.LinearOverlaps.Concat(intersections.CurvedOverlaps))
                    {
                        var a = overlap.FirstParameters.Min;
                        var b = overlap.FirstParameters.Max;
                        var c = overlap.SecondStartParameter;
                        var d = overlap.SecondEndParameter;
                        if (!(a < b) || c == d)
                            throw new ArithmeticException("A screw section overlap has no parameter width.");
                        cuts[i].AddRange([a, b]);
                        cuts[movedIndex].AddRange([c, d]);
                        coincidences.Add(new(i, copy, new(a, b), movedIndex, c, d));
                        coincidences.Add(c < d
                            ? new(movedIndex, -copy, new(c, d), i, a, b)
                            : new(movedIndex, -copy, new(d, c), i, b, a));
                        reach = copy;
                    }
                }
            }
        }
        if (reach == 0)
            return null;

        var result = ImmutableArray.CreateBuilder<Arc>();
        for (var i = 0; i < projected.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var curve = projected[i];
            var nextCuts = CompactCuts(curve, cuts[i], tolerance);
            for (var j = 1; j < nextCuts.Length; j++)
            {
                var interval = new ParameterInterval(nextCuts[j - 1], nextCuts[j]);
                var u = interval.Midpoint;
                var point = curve.Evaluate(u);
                var exposure = new ScrewArcExposure[2 * reach + 1];
                for (var copy = -reach; copy <= reach; copy++)
                {
                    if (copy == 0)
                        continue;
                    var coincidence = coincidences.FindIndex(hit => hit.Curve == i && hit.Copy == copy && hit.Domain.Contains(u));
                    exposure[copy + reach] = coincidence >= 0 ? MatchSide(projected, coincidences[coincidence], u) :
                        ClassifyPoint(projected, new(point.X - copy * pitch, point.Y, 0), token);
                }
                var first = curve.Evaluate(interval.Min);
                var last = curve.Evaluate(interval.Max, SplineKnotSide.Left);
                result.Add(new(i, interval, new(first.X, first.Y), new(last.X, last.Y), [.. exposure]));
            }
        }
        return new(reach, pitch, tolerance, result.ToImmutable());
    }

    private static BSplineCurve MapCurve(BSplineCurve curve, Func<Point3d, Point3d> map)
    {
        var controls = curve.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
            controls[i] = map(controls[i]);
        return BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
    }

    private static Bounds3d ReadBounds(BSplineCurve curve)
    {
        var bounds = Bounds3d.Empty;
        foreach (var control in curve.ControlPoints)
            bounds = bounds.Include(control);
        return bounds;
    }

    private static double[] CompactCuts(BSplineCurve curve, List<double> cuts, double tolerance)
    {
        cuts.Sort();
        var kept = new List<double> { curve.DomainStart };
        var previous = curve.Evaluate(curve.DomainStart);
        var last = curve.Evaluate(curve.DomainEnd);
        foreach (var parameter in cuts)
        {
            if (!(curve.DomainStart < parameter && parameter < curve.DomainEnd))
                continue;
            var point = curve.Evaluate(parameter);
            if (point.OffsetFrom(previous).Length <= tolerance || point.OffsetFrom(last).Length <= tolerance)
                continue;
            kept.Add(parameter);
            previous = point;
        }
        kept.Add(curve.DomainEnd);
        return [.. kept];
    }

    private static (double First, double Second) Polish(BSplineCurve first, BSplineCurve moved,
        SplineCurveIntersection hit, double tolerance)
    {
        var (a, b) = (hit.FirstParameter, hit.SecondParameter);
        for (var i = 0; i <= NewtonSteps; i++)
        {
            var (pa, ta) = first.EvaluateWithDerivative(a, i == 0 ? hit.FirstSide : SplineKnotSide.Left);
            var (pb, tb) = moved.EvaluateWithDerivative(b, i == 0 ? hit.SecondSide : SplineKnotSide.Left);
            var residual = Vector2d.FromXY(pa.OffsetFrom(pb));
            var rounding = 8 * (Math.BitIncrement(1d) - 1) * (1 + pa.OffsetFrom(default).Length);
            if (residual.Length <= rounding)
                return (a, b);
            if (!ta.TryUnitize(out var unitA) || !tb.TryUnitize(out var unitB))
                throw new ArithmeticException("A screw section has a stationary tangent at a crossing.");
            if (i == 0 && unitA.Cross(unitB).Length < Parallel)
                return (a, b);
            var da = Vector2d.FromXY(ta);
            var db = Vector2d.FromXY(tb);
            var determinant = da.Cross(db);
            if (i == NewtonSteps || determinant == 0)
            {
                if (residual.Length <= tolerance &&
                    (a == first.DomainStart || a == first.DomainEnd || b == moved.DomainStart || b == moved.DomainEnd))
                    return (a, b);
                break;
            }
            a = Math.Clamp(a - residual.Cross(db) / determinant, first.DomainStart, first.DomainEnd);
            b = Math.Clamp(b - residual.Cross(da) / determinant, moved.DomainStart, moved.DomainEnd);
        }
        throw new ArithmeticException("A screw section crossing did not converge.");
    }

    private static ScrewArcExposure MatchSide(BSplineCurve[] curves, Coincidence match, double parameter)
    {
        var fraction = (parameter - match.Domain.Min) / match.Domain.Length;
        var other = double.Lerp(match.OtherStart, match.OtherEnd, fraction);
        var a = curves[match.Curve].EvaluateWithDerivative(parameter).Derivative;
        var b = curves[match.Other].EvaluateWithDerivative(other).Derivative;
        var dot = a.Dot(b);
        if (dot > 0)
            return ScrewArcExposure.SameSide;
        if (dot < 0)
            return ScrewArcExposure.OppositeSide;
        throw new ArithmeticException("A coincident screw section arc has no consistent tangent.");
    }

    private static ScrewArcExposure ClassifyPoint(BSplineCurve[] curves, Point3d point, CancellationToken token)
    {
        var slack = 32 * (Math.BitIncrement(1d) - 1) * (1 + point.OffsetFrom(default).Length);
        for (var i = 0; i < 12; i++)
        {
            token.ThrowIfCancellationRequested();
            var (sine, cosine) = Math.SinCos(i * Math.PI / 12);
            var ray = new Vector3d(cosine, sine, 0);
            var normal = new Vector3d(-sine, cosine, 0);
            var crossings = 0;
            var proved = true;
            foreach (var curve in curves)
            {
                foreach (var hit in curve.IntersectPlane(new(point, normal)))
                {
                    var distance = hit.Point.OffsetFrom(point).Dot(ray);
                    if (!hit.IsRange && distance < -slack)
                        continue;
                    var u = hit.Parameters.Min;
                    var tangent = curve.EvaluateWithDerivative(u, hit.Side).Derivative;
                    if (hit.IsRange || distance <= slack || u == curve.DomainStart || u == curve.DomainEnd ||
                        !tangent.TryUnitize(out var unit) || Math.Abs(unit.Dot(normal)) <= Parallel)
                    {
                        proved = false;
                        break;
                    }
                    crossings++;
                }
                if (!proved)
                    break;
            }
            if (proved)
                return (crossings & 1) == 1 ? ScrewArcExposure.Inside : ScrewArcExposure.Outside;
        }
        throw new ArithmeticException("A screw section arc could not be classified against the neighbouring turn.");
    }
}
