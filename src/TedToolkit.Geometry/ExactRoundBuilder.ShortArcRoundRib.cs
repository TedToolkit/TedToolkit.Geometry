// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Fits the retained side of the short arc/cylinder crossing in SolidCore #17511.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record ShortArcRoundRib(BSplineCurve Spatial, BSplineCurve TorusParameters, BSplineCurve CylinderParameters,
        double LocusDeviation, double TorusLift, double CylinderLift);

    internal static bool TryFitShortArcRoundRib(ShortArcRoundCrossing geometry, Point3d capContact, bool reverse, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out ShortArcRoundRib? rib)
    {
        rib = null;
        token.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || geometry.Arms[1].Straight is not { } side)
            return false;
        var contact = geometry.EvaluateCrossings(Math.PI / 2);
        if (!(capContact.OffsetFrom(contact.OnArc).Length <= tolerance / 16 &&
                capContact.OffsetFrom(contact.PastArc).Length > 8 * tolerance))
            return false;
        var torus = geometry.Arc.Surface;
        var cylinder = side.Surface;
        var unit = new ParameterInterval(0, 1);
        if (torus is not { DegreeU: 2, DegreeV: 2 } || cylinder is not { DegreeU: 1, DegreeV: 2 } ||
            torus.ActiveSurfaceBounds.U != unit || torus.ActiveSurfaceBounds.V != unit ||
            cylinder.ActiveSurfaceBounds.V != unit || cylinder.ActiveSurfaceBounds.U.Min != 0)
            return false;

        try
        {
            var trace = new ShortArcRoundRibFit(geometry, torus.ActiveSurfaceBounds, cylinder.ActiveSurfaceBounds, tolerance, token);
            if (!trace.Fit(reverse, out var spatial, out var torusUv, out var cylinderUv, out var locus) ||
                !TryBoundShortArcRibLift(spatial, torusUv, torus, tolerance, token, out var torusLift) ||
                !TryBoundShortArcRibLift(spatial, cylinderUv, cylinder, tolerance, token, out var cylinderLift))
                return false;
            token.ThrowIfCancellationRequested();
            rib = new(spatial, torusUv, cylinderUv, locus, torusLift, cylinderLift);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryBoundShortArcRibLift(BSplineCurve spatial, BSplineCurve uv, BSplineSurface face, double tolerance,
        CancellationToken token, out double bound)
    {
        bound = 0;
        if (!spatial.Knots.SequenceEqual(uv.Knots))
            return false;
        var from = spatial.DomainStart;
        // Fit supplies a bounded cubic partition with the same clocks. Every positive
        // knot interval and its one-sided endpoints contributes to this full-domain bound.
        foreach (var to in spatial.Knots)
        {
            if (to == from)
                continue;
            token.ThrowIfCancellationRequested();
            if (!spatial.TryBoundLiftGap(uv, face, out var next, new ParameterInterval(from, to),
                    resolution: tolerance / 16, sufficientBound: tolerance / 2, cancellationToken: token) ||
                !(next <= tolerance / 2))
                return false;
            bound = Math.Max(bound, next);
            from = to;
        }
        return from == spatial.DomainEnd;
    }

    private sealed class ShortArcRoundRibFit(ShortArcRoundCrossing geometry, Bounds2d torusDomain, Bounds2d cylinderDomain,
        double tolerance, CancellationToken token)
    {
        private const int MaximumDepth = 12;
        private const int MaximumSpans = 512;
        private readonly List<Point3d> _spatial = [];
        private readonly List<Point3d> _torus = [];
        private readonly List<Point3d> _cylinder = [];
        private readonly List<double> _breaks = [0];
        private double _locus;

        internal bool Fit(bool reverse, [NotNullWhen(true)] out BSplineCurve? spatial,
            [NotNullWhen(true)] out BSplineCurve? torusUv, [NotNullWhen(true)] out BSplineCurve? cylinderUv, out double locus)
        {
            spatial = torusUv = cylinderUv = null;
            locus = 0;
            var start = Read(new(0, 0));
            var end = Read(new(1, 1));
            if (!Append(0, 1, start, end, 0))
                return false;
            var knots = new List<double>(3 * _breaks.Count + 2) { 0 };
            foreach (var station in _breaks)
                knots.AddRange([station, station, station]);
            knots.Add(1);
            spatial = Curve(_spatial);
            torusUv = Curve(_torus);
            cylinderUv = Curve(_cylinder);
            locus = _locus;
            return true;

            BSplineCurve Curve(List<Point3d> controls)
            {
                var curve = BSplineCurve.FromControlNet(3, controls.ToArray(), knots.ToArray());
                return reverse ? curve.Reverse() : curve;
            }
        }

        private bool Append(double a, double b, ShortArcRibSeries first, ShortArcRibSeries last, int depth)
        {
            token.ThrowIfCancellationRequested();
            if (_breaks.Count > MaximumSpans)
                return false;
            var span = new Interval(a, b);
            var whole = Read(span);
            var h = ((Interval)b).TightSubtract(a);
            var step = h.TightDivide(3);
            // The coefficient at order four already includes 1/4!. For Hermite
            // interpolation the remaining factor is at most h^4 / 16.
            var remainder = h.Square().Square().TightDivide(16).High;
            if (FitSeries(first.World, last.World, whole.World, step, remainder, out var xyz, out var spatialBound) &&
                FitSeries(first.Torus, last.Torus, whole.Torus, step, remainder, out var uvTorus, out var torusBound) &&
                FitSeries(first.Cylinder, last.Cylinder, whole.Cylinder, step, remainder, out var uvCylinder, out var cylinderBound) &&
                spatialBound <= tolerance / 16 && torusBound <= tolerance / (32 * geometry.GuideRadius) &&
                cylinderBound <= tolerance / 32 &&
                uvTorus.All(point => torusDomain.Contains(new(point.X, point.Y))) &&
                uvCylinder.All(point => cylinderDomain.Contains(new(point.X, point.Y))))
            {
                var skip = _spatial.Count == 0 ? 0 : 1;
                _spatial.AddRange(xyz.AsSpan(skip));
                _torus.AddRange(uvTorus.AsSpan(skip));
                _cylinder.AddRange(uvCylinder.AsSpan(skip));
                _breaks.Add(b);
                _locus = Math.Max(_locus, spatialBound);
                return true;
            }

            var midpoint = a + (b - a) / 2;
            if (depth == MaximumDepth || !(a < midpoint && midpoint < b))
                return false;
            var middle = Read(new(midpoint, midpoint));
            return Append(a, midpoint, first, middle, depth + 1) && Append(midpoint, b, middle, last, depth + 1);
        }

        private ShortArcRibSeries Read(Interval time)
        {
            IntervalTaylor t = time;
            t[1] = 1;
            var one = IntervalTaylor.FromInterval(1);
            var w = Interval.Outward(Math.Sqrt(.5), Math.Sqrt(.5));
            var rest = one - t;
            var cross = t * rest * w * (Interval)2;
            var tt = t.Square();
            var rr = rest.Square();
            var denominator = rr + cross + tt;
            var setback = tt * (Interval)geometry.Radius / denominator;
            var z = rr * (Interval)(-geometry.Radius) / denominator;
            var run = (Interval)geometry.DiagonalRun;
            var fall = (Interval)geometry.DiagonalFall;
            var guide = (Interval)geometry.GuideRadius;
            var diagonal = IntervalTaylor.FromInterval(run.Square() + fall.Square()).Sqrt();
            var anchor = IntervalTaylor.FromInterval(guide.TightMultiply(run)) / diagonal;
            var near = IntervalTaylor.FromInterval(guide) - anchor;
            var far = IntervalTaylor.FromInterval(guide) + anchor;
            var root = (near * (far - setback * (Interval)2)).Sqrt();
            var normal = setback - anchor;
            var x = (normal * fall + root * run) / diagonal;
            var y = (root * fall - normal * run) / diagonal;

            // Choose the root already proved to have x > 0 in the original quarter.
            // The quarter's rational inverse uses tan(azimuth/2) = y / (rho + x).
            var rho = IntervalTaylor.FromInterval(guide) - setback;
            var u = y / ((rho + x) * w + y * ((Interval)1).TightSubtract(w));
            // Stable difference between the original line station and the new station.
            var along = near * setback * (Interval)2 / ((near * far).Sqrt() + root);
            var across = one - t;
            if (time == (Interval)0)
            {
                // The geometry at the original upright is exactly at both chart ends.
                // These derivative zeros follow from q'(0) = 0.
                u[0] = 1;
                u[1] = default;
                along[0] = along[1] = default;
            }

            var frame = geometry.TopFrame;
            var world = new IntervalTaylorVector(
                Component(frame.Origin.X, frame.XAxis.X, frame.YAxis.X, frame.ZAxis.X),
                Component(frame.Origin.Y, frame.XAxis.Y, frame.YAxis.Y, frame.ZAxis.Y),
                Component(frame.Origin.Z, frame.XAxis.Z, frame.YAxis.Z, frame.ZAxis.Z));
            return new(world, new(u, across, default), new(along, across, default));

            IntervalTaylor Component(double offset, double dx, double dy, double dz) =>
                IntervalTaylor.FromInterval(offset) + x * (Interval)dx + y * (Interval)dy + z * (Interval)dz;
        }

        private static bool FitSeries(IntervalTaylorVector first, IntervalTaylorVector last, IntervalTaylorVector whole,
            Interval step, double remainder, out Point3d[] controls, out double bound)
        {
            controls = [];
            bound = double.PositiveInfinity;
            var x = Controls(first.X, last.X, whole.X, step, remainder, out var dx);
            var y = Controls(first.Y, last.Y, whole.Y, step, remainder, out var dy);
            var z = Controls(first.Z, last.Z, whole.Z, step, remainder, out var dz);
            if (!double.IsFinite(dx) || !double.IsFinite(dy) || !double.IsFinite(dz))
                return false;
            controls = [new(x[0], y[0], z[0]), new(x[1], y[1], z[1]), new(x[2], y[2], z[2]), new(x[3], y[3], z[3])];
            bound = ((Interval)dx).TightAdd(dy).TightAdd(dz).High;
            return double.IsFinite(bound);
        }

        private static double[] Controls(IntervalTaylor first, IntervalTaylor last, IntervalTaylor whole, Interval step, double remainder,
            out double bound)
        {
            Interval[] enclosure = [first[0], first[0].TightAdd(first[1].TightMultiply(step)),
                last[0].TightSubtract(last[1].TightMultiply(step)), last[0]];
            var values = new double[4];
            var displacement = 0d;
            for (var i = 0; i < values.Length; i++)
            {
                var exact = enclosure[i];
                values[i] = exact.Low / 2 + exact.High / 2;
                displacement = Math.Max(displacement, exact.TightSubtract(values[i]).Magnitude);
            }
            // Application of the same cubic basis to point controls cannot increase
            // their largest coordinate error because the Bernstein basis is convex.
            bound = ((Interval)whole[4].Magnitude).TightMultiply(remainder).TightAdd(displacement).High;
            return values;
        }

        private readonly record struct ShortArcRibSeries(IntervalTaylorVector World, IntervalTaylorVector Torus, IntervalTaylorVector Cylinder);
    }
}
