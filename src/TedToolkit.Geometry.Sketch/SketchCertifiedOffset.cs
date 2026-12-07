// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the certificate in SolidCraft's crates/sketch/src/freeform_offset.rs.

namespace TedToolkit.Geometry.Sketch;

internal static class SketchCertifiedOffset
{
    internal const double Tolerance = .002;
    private const int MaximumPieces = 256;
    internal const int MaximumNodes = 500;
    private const int MaximumDepth = 8;
    internal const int MaximumWork = 1_048_576;
    private const int MaximumCertificateAttempt = 65_536;
    private const double JointTolerance = 1e-7;
    private const double MaximumCoordinate = 1e9;
    private const double Separation = 1e-18;

    internal sealed record Plan(Point2d[] Sites, int Pieces, int Divisions, bool Closed);

    public static Plan? Fit(BSplineCurve source, double distance, int minimumDivisions, int? expectedPieces,
        bool? expectedClosed, bool canRefineSource, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            var spans = source.GetBezierSpans();
            if (spans.Length is 0 or > MaximumPieces)
                return null;
            if (expectedPieces is { } count && spans.Length != count)
            {
                var factor = spans.Length / count;
                if (!canRefineSource || spans.Length % count != 0 || !int.IsPow2(factor))
                    return null;
                minimumDivisions = Math.Max(1, minimumDivisions / factor);
            }
            var first = source.Evaluate(source.DomainStart);
            var end = source.Evaluate(source.DomainEnd, SplineKnotSide.Left);
            var closed = double.Hypot(first.X - end.X, first.Y - end.Y) < JointTolerance;
            if (expectedClosed is { } wasClosed && wasClosed != closed)
                return null;
            var origin = new Point2d(first.X, first.Y);
            var exact = Array.ConvertAll(spans, span => SketchOffsetBezier.FromExactSpan(span, origin));
            for (var index = 1; index < exact.Length; index++)
                if (!Joins(exact[index - 1], exact[index], distance))
                    return null;
            if (closed && !Joins(exact[^1], exact[0], distance))
                return null;

            var remaining = MaximumWork;
            for (var divisions = minimumDivisions; divisions <= MaximumPieces && spans.Length * divisions < MaximumNodes && remaining > 0;
                divisions *= 2)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var plan = TryFit(exact, origin, distance, divisions, closed, ref remaining, cancellationToken);
                if (plan is not null)
                    return plan;
            }
            return null;
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    private static Plan? TryFit(SketchOffsetBezier[] pieces, Point2d origin, double distance, int divisions, bool closed,
        ref int remaining, CancellationToken cancellationToken)
    {
        var count = pieces.Length * divisions;
        var sites = new Point2d[count + 1];
        var restricted = new SketchOffsetBezier[count];
        sites[0] = World(pieces[0].NormalSite(atEnd: false, distance));
        var next = 0;
        foreach (var piece in pieces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            Store(piece, divisions);
        }
        if (closed)
            sites[^1] = sites[0];
        foreach (var site in sites)
            if (!(Math.Abs(site.X) <= MaximumCoordinate && Math.Abs(site.Y) <= MaximumCoordinate))
                return null;

        PlanarFitSpan[] fit;
        try
        {
            fit = PlanarSplineFits.FitBezierSpans(sites, closed ? PlanarFitMode.Periodic : PlanarFitMode.Natural);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return null;
        }
        if (fit.Length != count)
            return null;
        var fitted = Array.ConvertAll(fit, span => SketchOffsetBezier.FromFit(span, origin));
        var allowance = Math.Min(remaining, MaximumCertificateAttempt);
        var budget = allowance;
        for (var index = 0; index < fitted.Length; index++)
        {
            if (!CertifySpan(restricted[index], fitted[index], distance, Tolerance, ref budget, cancellationToken))
            {
                remaining -= allowance - budget;
                return null;
            }
        }
        remaining -= allowance - budget;
        return IsSimple(fitted, closed, cancellationToken) ? new(sites, pieces.Length, divisions, closed) : null;

        void Store(SketchOffsetBezier piece, int parts)
        {
            if (parts == 1)
            {
                restricted[next++] = piece;
                sites[next] = World(piece.NormalSite(atEnd: true, distance));
                return;
            }
            var (left, right) = piece.Split(.5);
            Store(left, parts / 2);
            Store(right, parts / 2);
        }

        Point2d World(SketchOffsetVectorBounds bound)
        {
            var local = bound.Midpoint;
            return new(origin.X + local.X, origin.Y + local.Y);
        }
    }

    private static bool Joins(SketchOffsetBezier first, SketchOffsetBezier second, double distance) =>
        (first.NormalSite(atEnd: true, distance) - second.NormalSite(atEnd: false, distance)).Length.Upper <= JointTolerance;

    internal static bool CertifySpan(SketchOffsetBezier source, SketchOffsetBezier fit, double distance, double tolerance,
        ref int budget, CancellationToken cancellationToken) =>
        Certify(source, fit, distance, tolerance, MaximumDepth, false, ref budget, cancellationToken) ||
        Certify(source, fit, distance, tolerance, MaximumDepth, true, ref budget, cancellationToken);

    private static bool Certify(SketchOffsetBezier source, SketchOffsetBezier fit, double distance, double tolerance, int depth,
        bool align, ref int budget, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (budget == 0)
            return false;
        budget--;

        var first = (source.NormalSite(atEnd: false, distance) - fit.Site(atEnd: false)).Length.Upper;
        var last = (source.NormalSite(atEnd: true, distance) - fit.Site(atEnd: true)).Length.Upper;
        var endError = Math.Max(first, last);
        if (!(endError < tolerance))
            return false;
        var acceleration = source.OffsetSecondDerivative(distance);
        // The secant error of a function with bounded second derivative on
        // [0, 1] is at most one eighth of that bound.
        var bound = SketchOffsetInterval.At(endError + 1e-10) + (SketchOffsetInterval.At(acceleration) +
            SketchOffsetInterval.At(fit.CubicSecondDerivative())) * SketchOffsetInterval.At(.125);
        if (bound.Upper <= tolerance)
            return true;
        if (depth == 0)
            return false;

        var (leftSource, rightSource) = source.Split(.5);
        var parameter = .5;
        if (align)
        {
            var point = leftSource.NormalSite(atEnd: true, distance).Midpoint;
            var nearest = fit.ToCubic().SearchClosestPointFrom(new(point.X, point.Y, 0), .5, 1e-12, 1e-12, 20);
            if (nearest.Best is not { } result || !(result.Parameters.Min > 1e-9 && result.Parameters.Min < 1 - 1e-9))
                return false;
            parameter = result.Parameters.Min;
        }
        var (leftFit, rightFit) = fit.Split(parameter);
        return Certify(leftSource, leftFit, distance, tolerance, depth - 1, align, ref budget, cancellationToken) &&
            Certify(rightSource, rightFit, distance, tolerance, depth - 1, align, ref budget, cancellationToken);
    }

    private static bool IsSimple(SketchOffsetBezier[] pieces, bool closed, CancellationToken cancellationToken)
    {
        var hulls = new SketchOffsetVectorBounds[pieces.Length];
        var chords = new SketchOffsetVectorBounds[pieces.Length];
        for (var index = 0; index < pieces.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var span = pieces[index];
            var first = span.FitControl(0);
            var chord = span.FitControl(3) - first;
            var hull = first;
            for (var control = 1; control < 4; control++)
            {
                var point = span.FitControl(control);
                if ((point - span.FitControl(control - 1)).Dot(chord).Lower <= Separation)
                    return false;
                hull = SketchOffsetVectorBounds.Union(hull, point);
            }
            hulls[index] = hull;
            chords[index] = chord;
        }

        for (var index = 0; index < pieces.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (index + 1 < pieces.Length && !SeparatesJoint(index, index + 1))
                return false;
            if (closed && index == pieces.Length - 1 && !SeparatesJoint(index, 0))
                return false;
            for (var other = index + 2; other < pieces.Length; other++)
            {
                if (closed && index == 0 && other == pieces.Length - 1)
                    continue;
                var a = hulls[index];
                var b = hulls[other];
                if (Apart(a.X, b.X) || Apart(a.Y, b.Y))
                    continue;
                if (!Apart(Project(pieces[index], chords[index].Left), Project(pieces[other], chords[index].Left)) &&
                    !Apart(Project(pieces[index], chords[other].Left), Project(pieces[other], chords[other].Left)))
                    return false;
            }
        }
        return true;

        bool SeparatesJoint(int first, int second)
        {
            var joining = pieces[first].FitControl(3);
            var axis = chords[first] + chords[second];
            for (var index = 0; index < 3; index++)
                if ((pieces[first].FitControl(index) - joining).Dot(axis).Upper >= -Separation ||
                    (pieces[second].FitControl(index + 1) - joining).Dot(axis).Lower <= Separation)
                    return false;
            return true;
        }

        static bool Apart(SketchOffsetInterval a, SketchOffsetInterval b) => a.Upper < b.Lower || b.Upper < a.Lower;

        static SketchOffsetInterval Project(SketchOffsetBezier span, SketchOffsetVectorBounds axis)
        {
            var projection = span.FitControl(0).Dot(axis);
            for (var index = 1; index < 4; index++)
                projection = SketchOffsetInterval.Union(projection, span.FitControl(index).Dot(axis));
            return projection;
        }
    }
}
