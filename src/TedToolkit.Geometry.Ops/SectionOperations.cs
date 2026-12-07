// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/section_corners.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Measures the geometry of a section outline or an end's reach.</summary>
public static class SectionOperations
{
    /// <summary>Measures the chord winding, inward arcs, and sharpest line turn of a portable outline.</summary>
    /// <param name="outline">The portable outline in boundary order.</param>
    /// <returns>The measures in outline order. <see cref="SectionCornerTurns.IsOpenSection"/> identifies a concave section.</returns>
    public static SectionCornerTurns MeasureCornerTurns(PlanarProfileLoopRecord outline) =>
        SectionQueries.MeasureCornerTurns(PlanarProfileConverter.ToKernel(outline));

    /// <inheritdoc cref="SectionQueries.ReachThroughBox" path="/summary|/param"/>
    /// <returns>The farthest exit, or null for invalid input or when the target has no exit.</returns>
    public static double? ReachThroughBox(Point3d end, Vector3d direction, ReadOnlySpan<Quadrilateral3d> sections, Quadrilateral3d rectangle)
    {
        try
        {
            return SectionQueries.ReachThroughBox(end, direction, sections, rectangle);
        }
        catch (ArgumentException)
        {
            return null;
        }
    }

    /// <inheritdoc cref="SectionQueries.ReachThroughRounds"/>
    public static double ReachThroughRounds(Point3d end, Vector3d direction, ReadOnlySpan<Quadrilateral3d> sections,
        ReadOnlySpan<SectionRoundBar> bars, double maximum) => SectionQueries.ReachThroughRounds(end, direction, sections, bars, maximum);

    /// <summary>Measures the forward reach of a portable body.</summary>
    /// <param name="body">The portable body.</param>
    /// <inheritdoc cref="Brep.GetReachPast" path="/param|/returns|/exception"/>
    public static double GetReachPast(BrepRecord body, Point3d end, Vector3d direction) =>
        BrepConverter.ToKernel(body).GetReachPast(end, direction);

    /// <summary>Measures the signed extremes of a portable body in a plane frame.</summary>
    /// <param name="body">The portable body.</param>
    /// <inheritdoc cref="Brep.GetLevelsAlong" path="/param|/returns|/exception"/>
    public static ParameterInterval GetLevelsAlong(BrepRecord body, Point3d origin, Vector3d axisU, Vector3d axisV) =>
        BrepConverter.ToKernel(body).GetLevelsAlong(origin, axisU, axisV);
}
