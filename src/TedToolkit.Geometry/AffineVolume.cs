// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the transform-volume methods in SolidCore's geom/transform.rs.

namespace TedToolkit.Geometry;

/// <summary>Applies an affine transformation to a volume in the supplied coordinate frame.</summary>
public sealed class AffineVolume : VolumeMap3d
{
    /// <summary>Creates an affine volume with an optional placement frame.</summary>
    /// <param name="transform">The affine transformation in the frame's local coordinates.</param>
    /// <param name="frame">The orthonormal placement frame. The default is the world frame.</param>
    /// <exception cref="ArgumentException">The placement or affine coefficients are nonfinite or invalid.</exception>
    public AffineVolume(Transform3d transform, Frame3d frame = default) : base(frame)
    {
        if (!transform.Origin.IsFinite || !transform.XAxis.IsFinite ||
            !transform.YAxis.IsFinite || !transform.ZAxis.IsFinite)
            throw new ArgumentException("The affine coefficients must be finite.", nameof(transform));
        Transform = new(transform.Origin, transform.XAxis, transform.YAxis, transform.ZAxis);
    }

    /// <summary>Gets the affine transformation in the volume coordinate frame.</summary>
    public Transform3d Transform { get; }

    /// <inheritdoc />
    public override Bounds3d ParameterDomain => Bounds3d.Unbounded;

    /// <inheritdoc />
    /// <remarks>A singular affine map has no unique inverse candidate and returns an empty array.</remarks>
    public override Point3d[] GetInverseParameterGuesses(Point3d point)
    {
        return Transform.TryInverseTransform(ReadProjectionPoint(point), out var inverse) ? [inverse] : [];
    }

    private protected override Point3d EvaluateOriented(Point3d parameters, int order, Span<Vector3d> partials)
    {
        if (order > 0)
        {
            partials[PartialIndex(order, 1, 0, 0)] = Transform.XAxis;
            partials[PartialIndex(order, 0, 1, 0)] = Transform.YAxis;
            partials[PartialIndex(order, 0, 0, 1)] = Transform.ZAxis;
        }
        return OrientEvaluation(Transform.Transform(parameters), partials);
    }

    private protected override VolumeImageBounds EvaluateImageBounds(VolumeIntervalBox parameters)
    {
        var projection = parameters.ChangeCoordinates(Transform.XAxis, Transform.YAxis, Transform.ZAxis, Transform.Origin);
        var result = PlaceImageBounds(parameters, projection, projection, Frame3d.Identity);
        var placed = ComposeLocalSplineMap(Transform, VolumeInputSpace.Parameters);
        var aligned = parameters.ChangeCoordinates(placed.XAxis, placed.YAxis, placed.ZAxis, placed.Origin);
        if (parameters.IsFinite && !aligned.IsFinite)
            throw new ArithmeticException("The affine image bounds exceed the finite range.");
        return result with { AxisAligned = aligned.Encode() };
    }

    internal override bool TryGetSplineAffine(ReadOnlySpan<Point3d> controls, VolumeInputSpace inputSpace,
        out Transform3d transform)
    {
        transform = ComposeLocalSplineMap(Transform, inputSpace);
        return true;
    }
}
