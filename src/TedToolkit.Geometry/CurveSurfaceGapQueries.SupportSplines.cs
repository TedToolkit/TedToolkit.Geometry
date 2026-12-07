// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the piecewise parameter witnesses in SolidCore's offset/curve_on_surfaces.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    private static SupportProof? CreateSplineSupport(ICurve3d curve, ISurface3d surface, Bounds2d? rectangle,
        ParameterInterval range, double tolerance)
    {
        if (ReadSupportSpline(surface) is not { } spline)
            return null;
        Point3d origin;
        try
        {
            origin = curve.Evaluate(range.Min);
        }
        catch (ArithmeticException)
        {
            return null;
        }
        if (!origin.IsFinite)
            return null;
        var bounds = rectangle ?? spline.ActiveSurfaceBounds;
        var u = new SupportAxis(bounds.U, spline.KnotsU.ToArray(),
            spline.IsClosed(SurfaceParameterAxis.U, bounds, tolerance));
        var v = new SupportAxis(bounds.V, spline.KnotsV.ToArray(),
            spline.IsClosed(SurfaceParameterAxis.V, bounds, tolerance));
        var enclosure = OffsetSurfaceBox.Create(surface as OffsetSurface3d ?? new(spline, 0), origin);
        if (enclosure is null)
            return null;
        var projector = new SurfaceProjector(surface, bounds, u.IsClosed ? bounds.U : null, v.IsClosed ? bounds.V : null);
        var witness = new SplineSupportWitness(projector, enclosure, origin, u, v);
        return new(origin, witness.Read);
    }

    private sealed class SplineSupportWitness(SurfaceProjector projector, OffsetSurfaceBox enclosure,
        Point3d origin, SupportAxis u, SupportAxis v)
    {
        // A span is part of the key so that one-sided values at an authored knot are independent.
        private readonly Dictionary<(CurveTaylorSpan Span, double Parameter), Point2d> _feet = new();

        internal SupportResult Read(CurveTaylorSpan span, double a, double b, double tolerance, int remaining)
        {
            if (!TryFindFoot(span, a, tolerance, null, out var start) ||
                !TryFindFoot(span, b, tolerance, start, out var end))
                return new(false, EndpointMiss: true);
            var lifted = new Point2d(u.LiftNear(end.X, start.X), v.LiftNear(end.Y, start.Y));
            var cuts = new SortedSet<double> { 0, 1 };
            u.AddCuts(start.X, lifted.X, cuts);
            v.AddCuts(start.Y, lifted.Y, cuts);
            if (cuts.Count - 2 > remaining)
                return new(false, EndpointMiss: true);

            var previous = 0d;
            var extra = 0;
            foreach (var t in cuts.Skip(1))
            {
                var from = double.Lerp(a, b, previous);
                var to = double.Lerp(a, b, t);
                var (u0, u1) = u.ReadPiece(start.X, lifted.X, previous, t);
                var (v0, v1) = v.ReadPiece(start.Y, lifted.Y, previous, t);
                if (!TryCertifyPiece(span, from, to, new(u0, v0), new(u1, v1), tolerance))
                    return new(false, ExtraPieces: extra);
                if (t < 1)
                    extra++;
                previous = t;
            }
            return new(true, ExtraPieces: extra);
        }

        private bool TryFindFoot(CurveTaylorSpan span, double parameter, double tolerance, Point2d? hint, out Point2d foot)
        {
            if (_feet.TryGetValue((span, parameter), out foot))
                return true;
            if (!span.TryReadPoint(parameter, parameter, out var point))
                return false;
            var relative = point.Midpoint;
            var target = new Point3d(origin.X + relative.X, origin.Y + relative.Y, origin.Z + relative.Z);
            if (!target.IsFinite || !projector.TryProject(target, out var projection, tolerance, hint))
                return false;
            foot = projection.Parameters;
            _feet[(span, parameter)] = foot;
            return true;
        }

        private bool TryCertifyPiece(CurveTaylorSpan span, double a, double b, Point2d start, Point2d end, double tolerance)
        {
            var interior = new Point2d(double.Lerp(start.X, end.X, .5), double.Lerp(start.Y, end.Y, .5));
            if (!TryResidualAt(a, start, out var first) || !TryResidualAt(b, end, out var last))
                return false;
            var endpoint = Math.Max(first, last);
            if (a == b)
                return endpoint <= tolerance;
            var width = (Interval)b - a;
            var uv = new IntervalTaylorVector(ReadParameter(start.X, end.X, width),
                ReadParameter(start.Y, end.Y, width), default);
            if (!span.TryRead(a, b, out var curve) || !enclosure.TryReadSplineWitness(uv, interior, out var surface))
                return false;
            var residual = curve - surface;
            var error = SupportChordError(a, b, SupportNorm(residual.Read(2)));
            return Math.Min(SupportNorm(residual.Read(0)), ((Interval)endpoint + error).High) <= tolerance;

            bool TryResidualAt(double t, Point2d foot, out double distance)
            {
                distance = double.PositiveInfinity;
                if (!span.TryReadPoint(t, t, out Vector point) || !enclosure.TryReadSplineWitness(
                        new((Interval)foot.X, (Interval)foot.Y, default), interior, out var surfacePoint))
                    return false;
                distance = SupportNorm(point - surfacePoint.Read(0));
                return double.IsFinite(distance);
            }
        }

        private static IntervalTaylor ReadParameter(double start, double end, Interval width)
        {
            IntervalTaylor parameter = new Interval(Math.Min(start, end), Math.Max(start, end));
            parameter[1] = ((Interval)end - start) / width;
            return parameter;
        }
    }

    private sealed class SupportAxis(ParameterInterval domain, double[] knots, bool isClosed)
    {
        private readonly double[] _cuts = knots.Where(k => k > domain.Min && k < domain.Max)
            .Prepend(domain.Min).Append(domain.Max).Distinct().ToArray();

        internal bool IsClosed { get; } = isClosed;

        internal double LiftNear(double parameter, double reference) => IsClosed
            ? parameter + Math.Round((reference - parameter) / domain.Length) * domain.Length
            : parameter;

        internal void AddCuts(double start, double end, SortedSet<double> cuts)
        {
            if (start == end)
                return;
            foreach (var knot in _cuts)
            {
                Add(knot);
                if (IsClosed)
                {
                    Add(knot - domain.Length);
                    Add(knot + domain.Length);
                }
            }

            void Add(double knot)
            {
                var fraction = (knot - start) / (end - start);
                if (fraction > 0 && fraction < 1)
                    cuts.Add(fraction);
            }
        }

        internal (double Start, double End) ReadPiece(double start, double end, double from, double to)
        {
            var a = double.Lerp(start, end, from);
            var b = double.Lerp(start, end, to);
            var middle = double.Lerp(a, b, .5);
            var wrap = middle < domain.Min ? domain.Length : middle > domain.Max ? -domain.Length : 0;
            var first = Math.Clamp(a + wrap, domain.Min, domain.Max);
            var last = Math.Clamp(b + wrap, domain.Min, domain.Max);
            return (Snap(first), Snap(last));
        }

        private double Snap(double parameter)
        {
            // A split's reconstructed parameter can round to either side of the exact knot.
            var index = Array.BinarySearch(_cuts, parameter);
            if (index >= 0)
                return parameter;
            index = ~index;
            if (index < _cuts.Length && Math.BitIncrement(parameter) >= _cuts[index])
                return _cuts[index];
            return index > 0 && Math.BitDecrement(parameter) <= _cuts[index - 1] ? _cuts[index - 1] : parameter;
        }
    }
}
