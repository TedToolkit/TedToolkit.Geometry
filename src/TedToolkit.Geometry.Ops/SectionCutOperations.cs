// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the portable region seam in SolidCore's solidcore-ops/src/section_reach.rs.

using System.Runtime.InteropServices;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>Measures section cut geometry using portable profiles and frames.</summary>
public static class SectionCutOperations
{
    /// <summary>Gets the depths where the material boundaries from portable profiles coincide with a jog.</summary>
    /// <param name="face">The orthonormal frame of the planar section face.</param>
    /// <param name="material">The face regions. Straight sides of outer and hole loops contribute.</param>
    /// <param name="jogPoint">The point where the jog meets the face, in world coordinates.</param>
    /// <param name="first">The orthonormal frame that defines the measurement depths.</param>
    /// <param name="tolerance">The maximum horizontal deviation of either side endpoint from the jog.</param>
    /// <exception cref="ArgumentException">A frame does not have orthonormal axes.</exception>
    public static ParameterInterval[] GetJogMaterialSpans(FrameRecord face, ReadOnlySpan<PlanarProfileRegionRecord> material,
        Coordinate3 jogPoint, FrameRecord first, double tolerance)
    {
        var sides = new List<(Point2d Start, Point2d End)>();
        foreach (var region in material)
        {
            AddSides(region.Outer);
            foreach (var hole in region.Holes)
                AddSides(hole);
        }
        return SectionCutGeometry.GetJogMaterialSpans(ReadFrame(face), CollectionsMarshal.AsSpan(sides), Read(jogPoint),
            ReadFrame(first), tolerance);

        void AddSides(PlanarProfileLoopRecord loop)
        {
            foreach (var segment in loop.Segments)
                if (segment is ProfileLineRecord line)
                    sides.Add((new(line.Start.X, line.Start.Y), new(line.End.X, line.End.Y)));
        }
    }
}
