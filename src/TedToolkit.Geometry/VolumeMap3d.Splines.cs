// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the affine cases of SolidCore's MakeExactBSpline1stOutCurve and MakeExactBSpline1stOutSurface.

namespace TedToolkit.Geometry;

public abstract partial class VolumeMap3d
{
    internal ReadOnlySpan<VolumeMap3d> Stages => this is ComposedVolumeMap sequence ? sequence.Maps : new[] { this };

    internal virtual bool TryGetSplineAffine(ReadOnlySpan<Point3d> controls, VolumeInputSpace inputSpace,
        out Transform3d transform)
    {
        transform = default;
        return false;
    }

    private protected Transform3d ComposeLocalSplineMap(Transform3d local, VolumeInputSpace inputSpace)
    {
        var result = local.Then(Transform3d.FromFrame(Frame));
        if (inputSpace == VolumeInputSpace.Model)
            result = Transform3d.FromFrame(Frame.Inverse()).Then(result);
        if (!result.Origin.IsFinite || !result.XAxis.IsFinite || !result.YAxis.IsFinite || !result.ZAxis.IsFinite)
            throw new ArithmeticException("The placed affine spline map exceeds the finite range.");
        return result;
    }

    private protected bool TryReadConstantCoordinate(ReadOnlySpan<Point3d> controls, VolumeInputSpace inputSpace,
        int direction, out double value)
    {
        value = 0;
        if (controls.IsEmpty)
            return false;
        if (inputSpace == VolumeInputSpace.Parameters)
        {
            var first = Coordinate(controls[0]);
            foreach (var point in controls[1..])
                if (Coordinate(point) != first)
                    return false;
            value = first;
            return true;
        }
        var anchor = controls[0];
        var axis = direction switch { 0 => Frame.XAxis, 1 => Frame.YAxis, _ => Frame.ZAxis };
        foreach (var point in controls[1..])
        {
            var difference = point.OffsetFrom(anchor).Dot(axis);
            var scale = ProjectionMagnitude(point, axis) + ProjectionMagnitude(anchor, axis);
            if (!(double.IsFinite(scale) && Math.Abs(difference) <= 16 * (Math.BitIncrement(1d) - 1) * scale))
                return false;
        }
        value = anchor.OffsetFrom(Frame.Origin).Dot(axis);
        return double.IsFinite(value);

        double Coordinate(Point3d point) => direction switch { 0 => point.X, 1 => point.Y, _ => point.Z };

        static double ProjectionMagnitude(Point3d point, Vector3d axis) =>
            Math.Abs(point.X * axis.X) + Math.Abs(point.Y * axis.Y) + Math.Abs(point.Z * axis.Z);
    }
}

public sealed partial class TwistVolume
{
    internal override bool TryGetSplineAffine(ReadOnlySpan<Point3d> controls, VolumeInputSpace inputSpace,
        out Transform3d transform)
    {
        transform = default;
        if (!TryReadConstantCoordinate(controls, inputSpace, 2, out var height))
            return false;
        var (sine, cosine) = Math.SinCos(Angle(height));
        transform = ComposeLocalSplineMap(new(default, new(cosine, sine, 0), new(-sine, cosine, 0), new(0, 0, 1)), inputSpace);
        return true;
    }
}

public sealed partial class BendVolume
{
    internal override bool TryGetSplineAffine(ReadOnlySpan<Point3d> controls, VolumeInputSpace inputSpace,
        out Transform3d transform)
    {
        transform = default;
        if (!TryReadConstantCoordinate(controls, inputSpace, 1, out var sweep))
            return false;
        foreach (var point in controls)
            if (!ContainsParameters(inputSpace == VolumeInputSpace.Parameters ? point : Frame.ToLocal(point)))
                return false;
        var (sine, cosine) = Math.SinCos(sweep / NeutralRadius);
        transform = ComposeLocalSplineMap(new(default, new(cosine, sine, 0), default, new(0, 0, 1)), inputSpace);
        return true;
    }
}

public sealed partial class UnbendVolume
{
    internal override bool TryGetSplineAffine(ReadOnlySpan<Point3d> controls, VolumeInputSpace inputSpace,
        out Transform3d transform)
    {
        transform = default;
        if (controls.IsEmpty)
            return false;
        var anchor = ParameterPoint(controls[0]);
        var radius = double.Hypot(anchor.X, anchor.Y);
        if (!(radius > SingularityTolerance && double.IsFinite(radius)))
            return false;
        var u = anchor.X / radius;
        var v = anchor.Y / radius;
        var angle = Math.Atan2(anchor.Y, anchor.X);
        foreach (var point in controls[1..])
        {
            var p = ParameterPoint(point);
            var radial = p.X * u + p.Y * v;
            var transverse = p.Y * u - p.X * v;
            var scale = Math.Abs(p.Y * u) + Math.Abs(p.X * v);
            if (!(radial > SingularityTolerance && double.IsFinite(radial) && double.IsFinite(scale) &&
                  Math.Abs(transverse) <= 16 * (Math.BitIncrement(1d) - 1) * scale &&
                  Math.Abs(Math.Atan2(p.Y, p.X) - angle) < Math.PI))
                return false;
        }
        transform = ComposeLocalSplineMap(new(new(0, angle * NeutralRadius, 0), new(u, 0, 0), new(v, 0, 0), new(0, 0, 1)),
            inputSpace);
        return true;

        Point3d ParameterPoint(Point3d point) => inputSpace == VolumeInputSpace.Parameters ? point : Frame.ToLocal(point);
    }
}
