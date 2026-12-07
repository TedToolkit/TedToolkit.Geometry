// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts primitive/api_primitives.rs::create_pyramid in SolidCore. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Creates a solid pyramid with a square base and its apex on the frame's positive Z axis.</summary>
    /// <param name="frame">The base center, base axes, and direction toward the apex.</param>
    /// <param name="length">The finite side length of the base, greater than 1e-12.</param>
    /// <param name="height">The finite height, greater than 1e-12.</param>
    /// <returns>The closed body with five planar faces and shared edges.</returns>
    /// <exception cref="ArgumentException">The frame is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A dimension is invalid.</exception>
    /// <exception cref="ArithmeticException">The corners or faces cannot be represented.</exception>
    public static Brep CreatePyramid(Frame3d frame, double length, double height)
    {
        ValidateFrame(frame);
        RequireSolidDimension(length, nameof(length));
        RequireSolidDimension(height, nameof(height));
        var half = length / 2;
        Point3d[] points =
        [
            frame.ToWorld(new Point3d(-half, -half, 0)),
            frame.ToWorld(new Point3d(-half, half, 0)),
            frame.ToWorld(new Point3d(half, half, 0)),
            frame.ToWorld(new Point3d(half, -half, 0)),
        ];
        var plane = new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis.Scale(-1));
        return BuildPolygonalPyramid(points, plane, frame.Origin.Along(frame.ZAxis, height));
    }
}
