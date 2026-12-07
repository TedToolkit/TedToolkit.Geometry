// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the section location and frame transport in sweep/loft_rails/centerline.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A section plane with two in-plane axes and a reference center used to choose a path crossing.</summary>
public readonly record struct CenterlineSectionPlane(Point3d Origin, Vector3d XAxis, Vector3d YAxis, Point3d Middle);

/// <summary>Locates and moves cross-sections along a tangent path of lines and circular arcs.</summary>
public static class CenterlineLoftGeometry
{
    /// <summary>Returns one path arc-length fraction per section, choosing the crossing nearest the section middle.</summary>
    /// <param name="path">The centerline of tangent line and circular arc pieces.</param>
    /// <param name="sections">The section planes. Each plane's origin is the middle of its section.</param>
    /// <param name="cancellationToken">Cancels the section and path traversal.</param>
    /// <exception cref="ArgumentException">A plane is invalid, missed, or ambiguous, or the fractions are not strictly monotone.</exception>
    /// <exception cref="NotSupportedException">The path has a tangent break or a helix.</exception>
    public static ImmutableArray<double> GetSectionFractions(SweepStationPath path, ReadOnlySpan<Plane3d> sections,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(path);
        if (!path.CornerFractions.IsEmpty)
            throw new NotSupportedException("The centerline must be tangent at each join.");
        var fractions = ImmutableArray.CreateBuilder<double>(sections.Length);
        var rising = true;
        var falling = true;
        foreach (var section in sections)
        {
            var hits = path.GetPlaneCrossings(section, cancellationToken);
            var fraction = hits.Length switch
            {
                0 => throw new ArgumentException("The centerline does not reach a section plane.", nameof(sections)),
                1 => hits[0],
                _ => SelectCrossing(path, hits.AsSpan(), section.Origin),
            };
            if (fractions.Count > 0)
            {
                rising &= fractions[^1] < fraction;
                falling &= fractions[^1] > fraction;
            }
            fractions.Add(fraction);
        }
        if (!rising && !falling)
            throw new ArgumentException("The centerline must meet the sections in order along one traversal direction.", nameof(sections));
        return fractions.MoveToImmutable();
    }

    /// <summary>Moves the sections rigidly onto the straight path along the centerline's starting tangent.</summary>
    /// <remarks>Each section retains its offset and orientation relative to its crossing frame.</remarks>
    /// <exception cref="ArgumentException">A section frame is invalid or its plane cannot be located unambiguously in sequence.</exception>
    /// <exception cref="NotSupportedException">The path has a tangent break or a helix.</exception>
    public static ImmutableArray<CenterlineSectionPlane> Straighten(SweepStationPath path,
        ReadOnlySpan<CenterlineSectionPlane> sections, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(path);
        var planes = new Plane3d[sections.Length];
        for (var i = 0; i < sections.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var section = sections[i];
            if (!section.Origin.IsFinite || !section.Middle.IsFinite ||
                !section.XAxis.Cross(section.YAxis).TryUnitize(out var normal))
                throw new ArgumentException("A section requires finite coordinates and axes that span a plane.", nameof(sections));
            planes[i] = new(section.Middle, normal);
        }
        var fractions = GetSectionFractions(path, planes, cancellationToken);
        if (fractions.IsEmpty)
            return [];
        var frames = ReadFrames(path, fractions.AsSpan(), cancellationToken);
        var result = ImmutableArray.CreateBuilder<CenterlineSectionPlane>(sections.Length);
        for (var i = 0; i < sections.Length; i++)
        {
            var section = sections[i];
            var frame = frames[i];
            var back = frame.LinearMap.Transpose();
            var center = path.Start.Along(path.StartTangent, frame.Fraction * path.Length);
            result.Add(new(Move(section.Origin), back.Transform(section.XAxis), back.Transform(section.YAxis), Move(section.Middle)));

            Point3d Move(Point3d point) => center.Along(back.Transform(point.OffsetFrom(frame.Origin)), 1);
        }
        return result.MoveToImmutable();
    }

    internal static ImmutableArray<SweepStation> ReadFrames(SweepStationPath path, ReadOnlySpan<double> fractions,
        CancellationToken cancellationToken)
    {
        var requests = new SweepStationRequest[fractions.Length];
        for (var i = 0; i < requests.Length; i++)
            requests[i] = SweepStationRequest.At(fractions[i]);
        return path.GetStations(path.StartTangent, requests, cancellationToken: cancellationToken);
    }

    private static double SelectCrossing(SweepStationPath path, ReadOnlySpan<double> fractions, Point3d middle)
    {
        var best = double.PositiveInfinity;
        var next = double.PositiveInfinity;
        var chosen = 0d;
        foreach (var fraction in fractions)
        {
            var distance = path.GetPointAtFraction(fraction).OffsetFrom(middle).Length;
            if (distance < best)
            {
                next = best;
                best = distance;
                chosen = fraction;
            }
            else if (distance < next)
                next = distance;
        }
        if (!double.IsFinite(best) || next - best <= SweepStationPath.PointTolerance(middle))
            throw new ArgumentException("Two centerline crossings are equally near the section middle.");
        return chosen;
    }
}
