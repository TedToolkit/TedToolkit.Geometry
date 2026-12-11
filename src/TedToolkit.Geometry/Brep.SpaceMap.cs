// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Applies a certified affine SpaceMap to a whole SolidCore body.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Maps the whole body when the supplied spatial map certifies an affine image over its bounds.</summary>
    /// <remarks>A constant interval Jacobian and zero slack identify the affine map. A surface morph can also
    /// supply its exact affine transform directly. A map with only point evaluations cannot certify the body.</remarks>
    public bool TryMorphAffine(ISpaceMap3d map, [NotNullWhen(true)] out Brep? body)
    {
        ArgumentNullException.ThrowIfNull(map);
        if (map is SurfaceMorphMap surface)
            return TryMorphAffine(surface, out body);

        body = null;
        Bounds3d bounds;
        try
        {
            bounds = GetBounds();
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
        if (!bounds.IsValid || !bounds.IsBounded || !map.TryEncloseCenteredJet(bounds, out var jet) ||
            jet.Slack != new Bounds3d(new Point3d(0, 0, 0)) ||
            !TryColumn(jet.Jacobian.AlongX, out var x) || !TryColumn(jet.Jacobian.AlongY, out var y) ||
            !TryColumn(jet.Jacobian.AlongZ, out var z))
            return false;

        var center = bounds.Midpoint;
        if (!center.IsFinite || !map.TryMapPoint(center, out var image) || !image.IsFinite)
            return false;
        var linear = new Transform3d(default, x, y, z);
        var origin = image.OffsetFrom(linear.Transform(center)).AsPoint();
        var affine = linear.WithOrigin(origin);
        if (!origin.IsFinite ||
            !ExactVectorAlignment.HasExactAffineImage(center, new(x.X, y.X, z.X), origin.X, image.X) ||
            !ExactVectorAlignment.HasExactAffineImage(center, new(x.Y, y.Y, z.Y), origin.Y, image.Y) ||
            !ExactVectorAlignment.HasExactAffineImage(center, new(x.Z, y.Z, z.Z), origin.Z, image.Z))
            return false;
        try
        {
            body = Transform(affine);
            return true;
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        static bool TryColumn(Bounds3d bounds, out Vector3d column)
        {
            column = bounds.Min.OffsetFrom(default);
            return column.IsFinite && bounds.Min == bounds.Max && bounds.IsBounded;
        }
    }
}
