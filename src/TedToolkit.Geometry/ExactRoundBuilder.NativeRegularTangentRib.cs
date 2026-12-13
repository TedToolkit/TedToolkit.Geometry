// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the nonzero-speed branch of blend/fillet_geom/tangent_end_rib.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private readonly record struct NativeTangentRibStation(double Along, Point2d EndUv, Point3d Point);
    private readonly record struct NativeTangentRibCurves(BSplineCurve Spatial, BSplineCurve FilletUv, BSplineCurve EndUv);
    private readonly record struct NativeTangentRibSpanBound(NativeTangentRibSpanStatus Status, double Distance);
    private enum NativeTangentRibSpanStatus { Within, Open, Outside }

    // The station solve holds the transverse fillet parameter, solves the along-filleted
    // direction and both end-face UVs, and returns the point on the fillet surface. The
    // caller supplies the native ordinary/settled solve and its side test.
    private delegate NativeTangentRibStation? SolveNativeTangentRibStation(double section, double along, Point2d endUv);

    // The span checker reproduces the native ordinary/first-span certificate, including
    // Open at the tangent end. A null checker is the native path where a face is not enclosed.
    private delegate NativeTangentRibSpanBound BoundNativeTangentRibSpan(double from, NativeTangentRibStation a,
        double to, NativeTangentRibStation b, NativeTangentRibCurves curves, bool first);

    // Transfers the already-solved convex end rail vertices into the cusp's tangent-rib
    // stage. The preliminary generic rib supplies only endpoints and their two UV seeds.
    // The returned curves precede the native end-face trim re-drop and tolerance publication.
    private static bool TryRefitNativeRegularCuspRib(BSplineSurface round, BSplineSurface cap,
        OpenRoundEnd preliminary, BrepEdgeId tangentSeam, double approximationTolerance,
        bool adaptive, BoundNativeTangentRibSpan certify, CancellationToken cancellationToken,
        out NativeTangentRibCurves rib, out double? bound)
    {
        rib = default;
        bound = null;
        var tangentFirst = preliminary.FirstEdge == tangentSeam;
        if (tangentFirst == (preliminary.SecondEdge == tangentSeam))
            return false;
        var start = Endpoint(tangentFirst, out var firstSection);
        var end = Endpoint(!tangentFirst, out var lastSection);
        if (firstSection == lastSection || start.Along == end.Along)
            return false;

        return TryFitNativeRegularTangentRib(round, cap, firstSection, lastSection, sectionIsU: false,
            reverse: !tangentFirst, adaptive, start, end, approximationTolerance, Solve, certify,
            cancellationToken, out rib, out bound);

        NativeTangentRibStation Endpoint(bool first, out double section)
        {
            var fillet = preliminary.RoundTrim;
            var final = preliminary.CapTrim;
            var filletUv = fillet.Evaluate(first ? fillet.DomainStart : fillet.DomainEnd);
            var capUv = final.Evaluate(first ? final.DomainStart : final.DomainEnd);
            var cut = preliminary.Cut;
            section = filletUv.Y;
            return new(filletUv.X, new(capUv.X, capUv.Y), cut.Evaluate(first ? cut.DomainStart : cut.DomainEnd));
        }

        NativeTangentRibStation? Solve(double section, double along, Point2d capUv) =>
            SolveNativeRegularTangentRibPoint(round, cap, sectionIsU: false, section, along, capUv,
                start.Along, end.Along, settle: true, cancellationToken);
    }

    private static NativeTangentRibStation? SolveNativeRegularTangentRibPoint(BSplineSurface fillet, BSplineSurface end,
        bool sectionIsU, double section, double along, Point2d endUv, double initialAlong, double otherAlong,
        bool settle, CancellationToken cancellationToken)
    {
        const double effectiveZero = 1e-12;
        const int steps = 40;
        for (var i = 0; i < steps; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!Read(section, along, endUv, out var point, out var endPoint, out var a, out var b, out var c))
                return null;
            var residual = point.OffsetFrom(endPoint);
            var scale = Math.Max(1, point.MaximumMagnitude);
            if (residual.Length <= 4 * effectiveZero * scale && i > 0)
            {
                var answer = new NativeTangentRibStation(along, endUv, endPoint);
                if (settle)
                    answer = Settle(answer);
                return (answer.Along - initialAlong) * (otherAlong - initialAlong) <= 0 ? null : answer;
            }

            var determinant = a.Dot(b.Cross(c));
            if (Math.Abs(determinant) <= effectiveZero * a.Length * b.Length * c.Length)
                return null;
            var negativeResidual = residual.Scale(-1);
            along += negativeResidual.Dot(b.Cross(c)) / determinant;
            endUv = new(endUv.X + a.Dot(negativeResidual.Cross(c)) / determinant,
                endUv.Y + a.Dot(b.Cross(negativeResidual)) / determinant);
        }
        return null;

        NativeTangentRibStation Settle(NativeTangentRibStation initial)
        {
            var current = initial;
            var last = double.PositiveInfinity;
            for (var i = 0; i < steps; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!Read(section, current.Along, current.EndUv,
                        out var point, out var endPoint, out var a, out var b, out var c))
                    return initial;
                var residual = point.OffsetFrom(endPoint);
                var row0 = b.Cross(c);
                var row1 = c.Cross(a);
                var row2 = a.Cross(b);
                var determinant = a.Dot(row0);
                if (!(double.IsFinite(determinant) && determinant != 0))
                    return initial;
                var shiftA = Divide(row0, determinant).Dot(residual);
                var shiftX = Divide(row1, determinant).Dot(residual);
                var shiftY = Divide(row2, determinant).Dot(residual);
                if (!(double.IsFinite(shiftA) && double.IsFinite(shiftX) && double.IsFinite(shiftY)))
                    return initial;
                var size = Math.Max(Math.Abs(shiftA), Math.Max(Math.Abs(shiftX), Math.Abs(shiftY)));
                if (size == 0 || size >= last)
                    return current with { Point = endPoint };
                current = new(current.Along - shiftA, new(current.EndUv.X - shiftX, current.EndUv.Y - shiftY), endPoint);
                last = size;
            }

            return Read(section, current.Along, current.EndUv, out _, out var finalPoint, out _, out _, out _)
                ? current with { Point = finalPoint } : initial;
        }

        bool Read(double sigma, double alpha, Point2d uv, out Point3d point, out Point3d endPoint,
            out Vector3d a, out Vector3d b, out Vector3d c)
        {
            point = endPoint = default;
            a = b = c = default;
            var filletUv = sectionIsU ? new Point2d(sigma, alpha) : new(alpha, sigma);
            if (!fillet.ActiveSurfaceBounds.Contains(filletUv) || !end.ActiveSurfaceBounds.Contains(uv))
                return false;
            var (f, fu, fv) = fillet.EvaluateWithDerivatives(filletUv.X, filletUv.Y, SplineKnotSide.Right, SplineKnotSide.Right);
            var (e, eu, ev) = end.EvaluateWithDerivatives(uv.X, uv.Y, SplineKnotSide.Right, SplineKnotSide.Right);
            (point, endPoint, a, b, c) = (f, e, sectionIsU ? fv : fu, eu.Scale(-1), ev.Scale(-1));
            return true;
        }

        static Vector3d Divide(Vector3d x, double d) => new(x.X / d, x.Y / d, x.Z / d);
    }

    private static bool TryFitNativeRegularTangentRib(BSplineSurface fillet, BSplineSurface end,
        double firstSection, double lastSection, bool sectionIsU, bool reverse, bool adaptive,
        NativeTangentRibStation start, NativeTangentRibStation far, double tolerance,
        SolveNativeTangentRibStation solve, BoundNativeTangentRibSpan? checkSpan,
        CancellationToken cancellationToken, out NativeTangentRibCurves rib, out double? bound)
    {
        const int firstSpanCount = 8;
        const int maxSpanCount = 1024;
        rib = default;
        bound = null;

        var sites = new List<double>(firstSpanCount + 1);
        var stations = new List<NativeTangentRibStation>(firstSpanCount + 1);
        var off = new List<(int Index, NativeTangentRibStation Station)>();
        var spans = firstSpanCount;
        var hasStations = false;
        while (spans <= maxSpanCount)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!hasStations)
            {
                sites.Clear();
                stations.Clear();
                sites.Add(0);
                stations.Add(start);
                if (!ReadUniformStations())
                {
                    spans *= 2;
                    continue;
                }

                var last = stations[^1];
                if (last.Point.OffsetFrom(far.Point).Length > tolerance)
                    return false;
                stations[^1] = last with { Point = far.Point };
                hasStations = true;
            }

            var points = new Point3d[stations.Count];
            var filletParameters = new Point3d[stations.Count];
            var endParameters = new Point3d[stations.Count];
            for (var i = 0; i < stations.Count; i++)
            {
                var station = stations[i];
                var u = Section(sites[i]);
                points[i] = station.Point;
                filletParameters[i] = sectionIsU ? new(u, station.Along, 0) : new(station.Along, u, 0);
                endParameters[i] = new(station.EndUv.X, station.EndUv.Y, 0);
            }

            var knots = sites.ToArray();
            var fitted = new NativeTangentRibCurves(
                BSplineCurve.Interpolate(points, knots), BSplineCurve.Interpolate(filletParameters, knots),
                BSplineCurve.Interpolate(endParameters, knots));
            off.Clear();
            var solved = true;
            var open = false;
            var measured = 0d;
            for (var i = 0; i < spans && (adaptive || off.Count == 0); i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = stations[i];
                var b = stations[i + 1];
                var lo = sites[i];
                var hi = sites[i + 1];
                var midpointCheck = checkSpan is null;
                if (checkSpan is not null)
                {
                    var proof = checkSpan(lo, a, hi, b, fitted, i == 0);
                    if (proof.Status == NativeTangentRibSpanStatus.Within && proof.Distance <= tolerance)
                    {
                        measured = Math.Max(measured, proof.Distance);
                        continue;
                    }
                    if (proof.Status == NativeTangentRibSpanStatus.Open)
                        open = midpointCheck = true;
                }

                var t = .5 * (lo + hi);
                var along = .5 * (a.Along + b.Along);
                var uv = new Point2d(.5 * (a.EndUv.X + b.EndUv.X), .5 * (a.EndUv.Y + b.EndUv.Y));
                if (solve(Section(t), along, uv) is not { } sample)
                {
                    solved = false;
                    break;
                }
                if (midpointCheck && HoldsPoint(fitted, t, sample.Point))
                    continue;
                off.Add((i, sample));
            }

            if (solved && off.Count == 0)
            {
                rib = reverse ? new(fitted.Spatial.Reverse(), fitted.FilletUv.Reverse(), fitted.EndUv.Reverse()) : fitted;
                bound = checkSpan is not null && !open ? measured : null;
                return true;
            }
            if (!adaptive)
            {
                spans *= 2;
                hasStations = false;
                continue;
            }
            if (!solved || off.Count > maxSpanCount - spans)
                return false;
            for (var i = off.Count - 1; i >= 0; i--)
            {
                var (index, station) = off[i];
                var low = sites[index];
                var high = sites[index + 1];
                var mid = .5 * (low + high);
                if (!(low < mid && mid < high))
                    return false;
                sites.Insert(index + 1, mid);
                stations.Insert(index + 1, station);
            }
            spans += off.Count;
        }
        return false;

        double Section(double t) => firstSection + (lastSection - firstSection) * t;

        bool ReadUniformStations()
        {
            for (var i = 1; i <= spans; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var t = (double)i / spans;
                double along;
                Point2d uv;
                if (i == spans)
                {
                    along = far.Along;
                    uv = far.EndUv;
                }
                else if (i == 1)
                {
                    along = start.Along + (far.Along - start.Along) * t;
                    uv = new(start.EndUv.X + (far.EndUv.X - start.EndUv.X) * t,
                        start.EndUv.Y + (far.EndUv.Y - start.EndUv.Y) * t);
                }
                else
                {
                    var previous = stations[i - 1];
                    var before = stations[i - 2];
                    along = 2 * previous.Along - before.Along;
                    uv = new(2 * previous.EndUv.X - before.EndUv.X, 2 * previous.EndUv.Y - before.EndUv.Y);
                }
                if (solve(Section(t), along, uv) is not { } station)
                    return false;
                sites.Add(t);
                stations.Add(station);
            }
            return true;
        }

        bool HoldsPoint(NativeTangentRibCurves curves, double t, Point3d exact)
        {
            var filletUv = curves.FilletUv.Evaluate(t);
            var endUv = curves.EndUv.Evaluate(t);
            return curves.Spatial.Evaluate(t).OffsetFrom(exact).Length <= tolerance &&
                fillet.Evaluate(filletUv.X, filletUv.Y).OffsetFrom(exact).Length <= tolerance &&
                end.Evaluate(endUv.X, endUv.Y).OffsetFrom(exact).Length <= tolerance;
        }
    }
}
