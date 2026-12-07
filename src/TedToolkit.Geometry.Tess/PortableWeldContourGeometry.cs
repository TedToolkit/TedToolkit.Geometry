// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the record-facing entry points in solidcore-tess/src/weld_symbol.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

/// <summary>Creates geometric weld contour marks and V-groove dimensions for portable planar data.</summary>
public static class PortableWeldContourGeometry
{
    /// <summary>Creates the exact portable line or circular arc for the weld contour.</summary>
    /// <inheritdoc cref="WeldContourGeometry.CreateContourMark" path="/param|/remarks|/exception"/>
    /// <returns>The portable profile segment in its original traversal order.</returns>
    public static ProfileSegmentRecord CreateContourMark(Coordinate2 face, Coordinate2 tangent, Coordinate2 outward,
        double size, WeldContour contour) => PlanarProfileConverter.ToRecord(WeldContourGeometry.CreateContourMark(
            new(face.X, face.Y), new(tangent.X, tangent.Y), new(outward.X, outward.Y), size, contour));

    /// <inheritdoc cref="WeldContourGeometry.GetVGrooveHeight"/>
    public static double GetVGrooveHeight(double width) => WeldContourGeometry.GetVGrooveHeight(width);
}
