// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/torus_view.rs and vec_geom.rs::Vec3Geom::normalized.

namespace TedToolkit.Geometry;

/// <summary>Why a drawing view cannot show the true radius of a toroidal round.</summary>
public enum DrawingTubeCircleRefusal
{
    /// <summary>The two tube circles were located.</summary>
    None,
    /// <summary>The view is oblique or the axis projects to no usable direction.</summary>
    Leans,
    /// <summary>The torus axis or the view normal has no finite length greater than 10⁻⁹.</summary>
    NoDirection,
}

/// <summary>Locates true-radius circles of toroidal rounds in drawing views.</summary>
public static class DrawingRadiusDimension
{
    /// <summary>Finds the two tube centres when the view is square to the axis within the supplied lean.</summary>
    /// <param name="centre">The centre of the ring in model coordinates.</param>
    /// <param name="axis">The direction of the ring's axis.</param>
    /// <param name="majorRadius">The signed offset of a tube centre from the axis in model units.</param>
    /// <param name="viewNormal">The drawing plane normal.</param>
    /// <param name="lean">Maximum absolute dot product after normalizing both directions.</param>
    /// <param name="centres">First in the direction of the view normal crossed with the axis, then opposite.</param>
    /// <param name="refusal">The failed direction or viewing condition, or <see cref="DrawingTubeCircleRefusal.None"/>.</param>
    /// <returns>True when the tube's radius reads true in this view.</returns>
    public static bool TryGetTubeCentres(Point3d centre, Vector3d axis, double majorRadius, Vector3d viewNormal,
        double lean, out (Point3d First, Point3d Second) centres, out DrawingTubeCircleRefusal refusal)
    {
        centres = default;
        if (!TryDirection(axis, out var z) || !TryDirection(viewNormal, out var normal))
        {
            refusal = DrawingTubeCircleRefusal.NoDirection;
            return false;
        }
        if (Math.Abs(normal.Dot(z)) > lean || !TryDirection(normal.Cross(z), out var side))
        {
            refusal = DrawingTubeCircleRefusal.Leans;
            return false;
        }

        centres = (centre.Along(side, majorRadius), centre.Along(side, -majorRadius));
        refusal = DrawingTubeCircleRefusal.None;
        return true;
    }

    /// <summary>Gets a point on a view circle at an angle in radians from its unit X axis toward its unit Y axis.</summary>
    public static Point3d CirclePoint(Point3d centre, Vector3d xAxis, Vector3d yAxis, double radius, double angle) =>
        centre.Along(xAxis.Scale(Math.Cos(angle)).Add(yAxis.Scale(Math.Sin(angle))), radius);

    /// <summary>Tests whether two rounds lie on the same torus, allowing opposite axis directions.</summary>
    /// <param name="first">The first toroidal surface.</param>
    /// <param name="second">The second toroidal surface.</param>
    /// <param name="tolerance">Strict upper bound on the centre distance and each absolute radius difference.</param>
    /// <param name="sameWay">Strict lower bound on the absolute cosine between the axes.</param>
    /// <returns>True when all four comparisons pass.</returns>
    public static bool SameTorus(ToroidalSurface3d first, ToroidalSurface3d second, double tolerance, double sameWay)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        return Math.Sqrt(first.Frame.Origin.OffsetFrom(second.Frame.Origin).LengthSquared) < tolerance &&
            Math.Abs(first.Frame.ZAxis.Dot(second.Frame.ZAxis)) > sameWay &&
            Math.Abs(first.MajorRadius - second.MajorRadius) < tolerance &&
            Math.Abs(first.MinorRadius - second.MinorRadius) < tolerance;
    }

    private static bool TryDirection(Vector3d vector, out Vector3d unit)
    {
        // Vec3Geom::normalized checks the direct squared sum, including overflow.
        var length = Math.Sqrt(vector.LengthSquared);
        if (!(length > 1e-9 && double.IsFinite(length)))
        {
            unit = default;
            return false;
        }
        unit = vector.Divide(length);
        return true;
    }
}
