// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts strip_direction and strip_defects in SolidCore's plate_contact.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The complete band of a contact strip and the defects interrupting possible tab placement.</summary>
/// <param name="Along">The longitudinal extent in the strip direction.</param>
/// <param name="Across">The transverse extent to the left of the strip direction.</param>
/// <param name="Defects">Holes and outer-boundary runs away from the edges of the band.</param>
public sealed record PlateStripBand(ParameterInterval Along, ParameterInterval Across, ImmutableArray<PlateStripDefect> Defects);

public static partial class PlateContactQueries
{
    /// <summary>Finds the run of a plate strip in the receiving contact frame.</summary>
    /// <param name="frame">The receiving plane's frame.</param>
    /// <param name="lower">The outward oriented face at the lower transverse level of the strip.</param>
    /// <returns>The unit run direction in the frame's XY coordinates.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The frame, plane, or projected face normal is invalid.</exception>
    public static Vector2d GetStripRun(Frame3d frame, Plane3d lower)
    {
        if (!frame.IsValid())
            throw new ArgumentOutOfRangeException(nameof(frame));
        ReadPlaneOffset(lower, nameof(lower));
        var u = lower.Normal.Dot(frame.XAxis);
        var v = lower.Normal.Dot(frame.YAxis);
        var length = double.Hypot(u, v);
        if (!(length > Math.Sin(AngularSlack) && double.IsFinite(length)))
            throw new ArgumentOutOfRangeException(nameof(lower), "The face normal must have an in-plane component.");
        return new(-v / length, u / length);
    }

    /// <summary>Measures the holes and recessed outer runs of a contact strip in a given direction.</summary>
    /// <param name="strip">The planar contact profile in the receiving frame.</param>
    /// <param name="run">The unit longitudinal direction in the profile's plane.</param>
    /// <param name="tolerance">The finite positive geometric tolerance for deciding whether a segment lies on a band edge.</param>
    /// <returns>The band and defects to use when splitting it into usable stretches.</returns>
    /// <exception cref="ArgumentNullException">The strip is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The direction or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The strip geometry cannot be bounded.</exception>
    public static PlateStripBand GetStripBand(PlanarProfileRegion strip, Vector2d run, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(strip);
        if (!(Math.Abs(double.Hypot(run.X, run.Y) - 1) <= 1e-9))
            throw new ArgumentOutOfRangeException(nameof(run));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var left = new Vector2d(-run.Y, run.X);
        var band = Project(strip.Outer, run);
        var transverse = Project(strip.Outer, left);
        var defects = ImmutableArray.CreateBuilder<PlateStripDefect>();
        foreach (var hole in strip.Holes.AsSpan())
            defects.Add(new(Project(hole, run), Project(hole, left).Length));

        var outer = strip.Outer.Segments;
        var reaches = new (ParameterInterval U, ParameterInterval V, bool OnSide)[outer.Length];
        var firstSide = -1;
        for (var i = 0; i < outer.Length; i++)
        {
            if (!GussetGeometry3d.TryGetDirectionalExtent(outer[i], run, out var lowU, out var highU) ||
                !GussetGeometry3d.TryGetDirectionalExtent(outer[i], left, out var lowV, out var highV))
                throw new NotSupportedException("A contact strip segment could not be bounded.");
            var u = ParameterInterval.FromEndpoints(lowU, highU);
            var v = ParameterInterval.FromEndpoints(lowV, highV);
            var onSide = AtEdge(u, band.Min) || AtEdge(u, band.Max) || AtEdge(v, transverse.Min) || AtEdge(v, transverse.Max);
            reaches[i] = (u, v, onSide);
            if (onSide && firstSide < 0)
                firstSide = i;
        }

        var along = ParameterInterval.Empty;
        var across = ParameterInterval.Empty;
        if (firstSide >= 0)
        {
            for (var offset = 1; offset <= reaches.Length; offset++)
            {
                var (u, v, onSide) = reaches[(firstSide + offset) % reaches.Length];
                if (!onSide)
                {
                    if (along.IsInitial)
                        (along, across) = (u, v);
                    else
                    {
                        along = along.Include(u.Min).Include(u.Max);
                        across = across.Include(v.Min).Include(v.Max);
                    }
                }
                else if (!along.IsInitial)
                {
                    defects.Add(new(along, across.Length));
                    along = ParameterInterval.Empty;
                    across = ParameterInterval.Empty;
                }
            }
        }
        return new(band, transverse, defects.ToImmutable());

        bool AtEdge(ParameterInterval extent, double side) =>
            Math.Abs(extent.Min - side) <= tolerance && Math.Abs(extent.Max - side) <= tolerance;

        static ParameterInterval Project(PlanarProfileLoop loop, Vector2d direction) =>
            TryGetProfileExtent(loop, direction, out var extent) ? extent :
                throw new NotSupportedException("A contact strip loop could not be bounded.");
    }
}
