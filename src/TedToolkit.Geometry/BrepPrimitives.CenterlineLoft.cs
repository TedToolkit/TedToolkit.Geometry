// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts loft_centerline in sweep/loft_rails/centerline.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A centerline loft and the measured path fractions of its authored sections.</summary>
/// <param name="Body">The interpolated sheet or capped solid.</param>
/// <param name="WireCount">The total number of authored and inserted wires.</param>
/// <param name="SectionFractions">Arc-length fractions in the input sections' order.</param>
public sealed record CenterlineLoftResult(Brep Body, int WireCount, ImmutableArray<double> SectionFractions);

public static partial class BrepPrimitives
{
    /// <summary>Builds a cubic skin through sections carried by the centerline's rotation-minimizing frames.</summary>
    /// <param name="sections">Two to 100 ordered sections, with corresponding curves in compatible spline spaces.</param>
    /// <param name="centerline">A tangent chain of lines and circular arcs intersecting the sections in sequence.</param>
    /// <param name="capEnds">Whether to close the skin with planar end caps.</param>
    /// <param name="modelTolerance">The finite positive tolerance for section geometry and topology.</param>
    /// <param name="cancellationToken">Cancels construction and skinning.</param>
    /// <remarks>Intermediate wires are exact at their stations. The cubic skin interpolates those wires.</remarks>
    /// <exception cref="ArgumentException">An input is invalid, a section crossing is ambiguous, or the centerline misses a section.</exception>
    /// <exception cref="NotSupportedException">The path has corners or helices, or section curves have incompatible spline bases.</exception>
    /// <exception cref="InvalidOperationException">The requested end caps cannot form a closed solid.</exception>
    public static CenterlineLoftResult CreateCenterlineLoft(ReadOnlySpan<RailLoftSection> sections, SweepStationPath centerline,
        bool capEnds = true, double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(centerline);
        ValidateProfileLoftTolerance(modelTolerance);
        if (sections.Length is < 2 or > 100)
            throw new ArgumentOutOfRangeException(nameof(sections));
        var world = ReadCenterlineLoftProfiles(sections, modelTolerance, cancellationToken);
        var planes = new Plane3d[sections.Length];
        for (var i = 0; i < planes.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            planes[i] = new(RailWireCentroid(world[i]), sections[i].Plane.Normal);
        }
        var crossings = CenterlineLoftGeometry.GetSectionFractions(centerline, planes, cancellationToken);
        var authoredFrames = CenterlineLoftGeometry.ReadFrames(centerline, crossings.AsSpan(), cancellationToken);
        var local = new BSplineCurve[world.Length][];
        for (var i = 0; i < local.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var frame = authoredFrames[i];
            var inverse = frame.LinearMap.Transpose();
            local[i] = Array.ConvertAll(world[i], curve => MapProfile(curve, point =>
                inverse.Transform(point.OffsetFrom(frame.Origin)).AsPoint()));
        }

        var first = crossings[0];
        var scale = crossings[^1] - first;
        var paths = sections.Length > 2 ? InterpolateLoftControls(local, [.. crossings.Select(u => (u - first) / scale)]) : null;
        var dense = centerline.GetSkinFractions();
        var stationFractions = new List<double>();
        var spanStarts = new int[sections.Length];
        for (var i = 0; i < sections.Length - 1; i++)
        {
            var a = crossings[i];
            var b = crossings[i + 1];
            var low = Math.Min(a, b);
            var high = Math.Max(a, b);
            var count = Math.Max(1, dense.Count(fraction => fraction > low && fraction < high));
            for (var j = 1; j <= count; j++)
                stationFractions.Add(a + (b - a) * (j / (double)(count + 1)));
            spanStarts[i + 1] = stationFractions.Count;
        }

        var frames = CenterlineLoftGeometry.ReadFrames(centerline, [.. stationFractions], cancellationToken);
        var wires = new BSplineCurve[world.Length + frames.Length][];
        for (var i = 0; i < world.Length; i++)
        {
            wires[i + spanStarts[i]] = world[i];
            if (i == world.Length - 1)
                break;
            for (var j = spanStarts[i]; j < spanStarts[i + 1]; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var frame = frames[j];
                var curves = BlendLoftCurves(local[0], local[^1], paths, (frame.Fraction - first) / scale);
                wires[i + j + 1] = Array.ConvertAll(curves, curve => MapProfile(curve, point =>
                    frame.Origin.Along(frame.LinearMap.Transform(point.OffsetFrom(default)), 1)));
            }
        }

        var body = CreateProfileLoft(wires, 3, capEnds ? StationSweepEnds.Capped : StationSweepEnds.Open,
            modelTolerance, cancellationToken).Body;
        return new(body, wires.Length, crossings);
    }

    private static BSplineCurve[][] ReadCenterlineLoftProfiles(ReadOnlySpan<RailLoftSection> sections, double tolerance,
        CancellationToken cancellationToken)
    {
        var world = new BSplineCurve[sections.Length][];
        for (var i = 0; i < world.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var section = sections[i] ?? throw new ArgumentException("A loft section is null.", nameof(sections));
            if (!section.Plane.Origin.IsFinite || !section.Plane.Normal.TryUnitize(out _) ||
                section.Curves.IsDefaultOrEmpty || section.Curves.Length > 1000)
                throw new ArgumentException("Each loft section requires a finite plane and one to 1,000 curves.", nameof(sections));
            if (i > 0 && world[0].Length != section.Curves.Length)
                throw new NotSupportedException("The section curves do not pair.");
            world[i] = ReadSweepProfile(section.Curves.AsSpan(), tolerance, nameof(sections));
        }

        for (var j = 0; j < world[0].Length; j++)
        {
            var partner = world.FirstOrDefault(section => IsRational(section[j]));
            if (partner is not null)
            {
                var weights = partner[j].Weights;
                foreach (var section in world)
                {
                    var curve = section[j];
                    if (!IsRational(curve) && curve.ControlPoints.Length == weights.Length && IsStraight(curve.ControlPoints))
                        section[j] = BSplineCurve.FromControlNet(curve.Degree, curve.ControlPoints, curve.Knots, weights);
                }
            }
            for (var i = 1; i < world.Length; i++)
                RequirePairedRailCurves(world[0][j], world[i][j]);
        }
        return world;

        static bool IsRational(BSplineCurve curve)
        {
            foreach (var weight in curve.Weights)
                if (Math.Abs(weight - 1) > 1e-12)
                    return true;
            return false;
        }

        static bool IsStraight(ReadOnlySpan<Point3d> controls)
        {
            var bounds = Bounds3d.Empty;
            var start = controls[0];
            var farthest = default(Vector3d);
            foreach (var point in controls)
            {
                bounds = bounds.Include(point);
                var offset = point.OffsetFrom(start);
                if (offset.Length > farthest.Length)
                    farthest = offset;
            }
            if (!farthest.TryUnitize(out var unit))
                return true;
            var tolerance = bounds.Size.Length * 1e-9;
            foreach (var point in controls)
            {
                var offset = point.OffsetFrom(start);
                if (offset.Subtract(unit.Scale(offset.Dot(unit))).Length > tolerance)
                    return false;
            }
            return true;
        }
    }
}
