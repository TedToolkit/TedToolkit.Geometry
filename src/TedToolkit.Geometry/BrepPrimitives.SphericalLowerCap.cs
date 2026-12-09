// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep CreateSphericalLowerCapCell(Frame3d frame, double radius, double level, double tolerance)
    {
        var boundary = new SolidBoundary(tolerance);
        var (_, rim) = AddSphereBand(boundary, frame, radius, -radius, level, inward: false);
        AddConicCap(boundary, frame.Translate(frame.ZAxis.Scale(level)), rim.Radius, rim.Edge, bottom: false);
        return boundary.Build();
    }
}

