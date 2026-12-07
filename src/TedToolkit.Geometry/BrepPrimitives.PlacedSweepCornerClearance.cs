// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the linear-section witnesses in sweep/segments.rs::section_past_corner.

namespace TedToolkit.Geometry;

/// <summary>A placed Follow sweep whose section is proved to extend past a path corner.</summary>
public sealed class SweepSectionPastCornerException : ArgumentException
{
    internal SweepSectionPastCornerException(int pieceIndex, double reach, double radius)
        : base(FormattableString.Invariant($"The sweep section reaches {reach:R} at path piece {pieceIndex}, past the corner radius {radius:R}."), "profile") =>
        (PieceIndex, Reach, Radius) = (pieceIndex, reach, radius);

    /// <summary>The zero-based index of the first proved offending corner.</summary>
    public int PieceIndex { get; }

    /// <summary>The estimated inward reach from the path at that corner.</summary>
    public double Reach { get; }

    /// <summary>The estimated radius of that path corner.</summary>
    public double Radius { get; }
}

public static partial class BrepPrimitives
{
    private static void CheckPlacedSweepCornerClearance(ReadOnlySpan<ICurve3d> profile,
        ReadOnlySpan<SweepPathSegment> segments)
    {
        if (profile[0] is not LineSegment3d first || profile.Length > int.MaxValue / 2)
            return;

        var origin = new RoundedVector3d(first.Start);
        var endpoints = new RoundedVector3d[2 * profile.Length];
        for (var i = 0; i < profile.Length; i++)
        {
            if (profile[i] is not LineSegment3d line || !line.Start.IsFinite || !line.End.IsFinite)
                return;
            endpoints[2 * i] = new RoundedVector3d(line.Start) - origin;
            endpoints[2 * i + 1] = new RoundedVector3d(line.End) - origin;
        }

        var leaving = segments[0].Line is { } startLine
            ? new RoundedVector3d(startLine.End) - new RoundedVector3d(startLine.Start)
            : segments[0].Rotation is { } startArc
                ? new RoundedVector3d(startArc.Axis).Cross(new RoundedVector3d(startArc.Start) - new RoundedVector3d(startArc.Center))
                : default;
        if (!TryGetCornerUnit(leaving, out var direction))
            return;

        // Linear sections are contained by their endpoints. Use the lower size bound when
        // proving the whole section lies in the perpendicular slab at the authored pose.
        var size = 1d;
        var height = 0d;
        foreach (var point in endpoints)
        {
            var distance = point.ScaledLength();
            var planeOffset = point.Dot(direction);
            if (!distance.IsFinite || !planeOffset.IsFinite)
                return;
            size = Math.Max(size, distance.Low);
            height = Math.Max(height, planeOffset.Magnitude);
        }

        var slab = (RoundedInterval)size * 1e-9 * (1 - CertifiedGeometry.Gamma(8));
        if (!slab.IsFinite || height > slab.Low)
            return;

        for (var i = 0; i < segments.Length; i++)
        {
            if (segments[i].Line is { } line)
            {
                var step = new RoundedVector3d(line.End) - new RoundedVector3d(line.Start);
                for (var j = 0; j < endpoints.Length; j++)
                    endpoints[j] += step;
                continue;
            }

            if (segments[i].Rotation is not { } arc || !TryGetCornerUnit(new(arc.Axis), out var axis))
                return;

            var center = new RoundedVector3d(arc.Center) - origin;
            var arm = new RoundedVector3d(arc.Start) - new RoundedVector3d(arc.Center);
            var radial = axis.Cross(arm.Cross(axis));
            var radius = radial.ScaledLength();
            if (!radius.IsFinite || !(radius.Low > 0))
                return;

            if (TryGetCornerBand(arm.ScaledLength(), out var band))
            {
                var inward = radial / ((RoundedInterval)0 - radius);
                var past = double.NegativeInfinity;
                foreach (var point in endpoints)
                {
                    var reachPastAxis = (point - center).Dot(inward);
                    if (reachPastAxis.IsFinite && reachPastAxis.Low > band.High)
                        past = Math.Max(past, double.Lerp(reachPastAxis.Low, reachPastAxis.High, .5));
                }

                if (double.IsFinite(past))
                {
                    var representativeRadius = double.Lerp(radius.Low, radius.High, .5);
                    var reach = representativeRadius + past;
                    if (double.IsFinite(reach))
                        throw new SweepSectionPastCornerException(i, reach, representativeRadius);
                }
            }

            // Carry the same authored endpoints through the entire path. Rodrigues' formula
            // operates on interval coordinates so the next corner sees all earlier rounding.
            var (sine, cosine) = EncloseCornerTurn(arc.AngleRadians);
            var oneMinusCosine = (RoundedInterval)1 - cosine;
            for (var j = 0; j < endpoints.Length; j++)
            {
                var offset = endpoints[j] - center;
                endpoints[j] = center + offset * cosine + axis.Cross(offset) * sine +
                    axis * (axis.Dot(offset) * oneMinusCosine);
            }
        }
    }

    private static bool TryGetCornerUnit(RoundedVector3d vector, out RoundedVector3d unit)
    {
        var length = vector.ScaledLength();
        unit = default;
        if (!length.IsFinite || !(length.Low > 0))
            return false;
        unit = vector / length;
        return unit.IsFinite;
    }

    private static bool TryGetCornerBand(RoundedInterval featureSize, out RoundedInterval band)
    {
        band = default;
        // These are the explicit model-size bins in geom/tol.rs. Use the upper size bound
        // so a radius near a bin boundary cannot select an overly small refusal threshold.
        if (!featureSize.IsFinite || featureSize.Low < .00005 || featureSize.High > 5e6)
            return false;
        var zone = featureSize.High switch
        {
            < .005 => 1e-7,
            < .5 => 1e-6,
            <= 500 => 1e-5,
            <= 50000 => 1e-4,
            _ => 1e-3
        };
        band = (RoundedInterval)zone * RoundedInterval.Outward(Math.Sqrt(2), Math.Sqrt(2));
        return true;
    }

    private static (RoundedInterval Sine, RoundedInterval Cosine) EncloseCornerTurn(double angle)
    {
        // The classified arc angle is at most one turn. The alternating Taylor terms
        // are decreasing at these final orders, so the next term encloses the tail.
        var negativeSquare = ((RoundedInterval)0 - angle) * angle;
        RoundedInterval sine = angle;
        RoundedInterval cosine = 1;
        var sineTerm = sine;
        var cosineTerm = cosine;
        for (var i = 1; i <= 20; i++)
        {
            var twice = 2 * i;
            sineTerm = sineTerm * negativeSquare / (twice * (twice + 1));
            cosineTerm = cosineTerm * negativeSquare / (twice * (twice - 1));
            sine += sineTerm;
            cosine += cosineTerm;
        }

        var sineTail = (sineTerm * negativeSquare / (42 * 43)).Magnitude;
        var cosineTail = (cosineTerm * negativeSquare / (42 * 41)).Magnitude;
        return (sine + new RoundedInterval(-sineTail, sineTail), cosine + new RoundedInterval(-cosineTail, cosineTail));
    }
}
