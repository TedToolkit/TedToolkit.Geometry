// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ProjectedCurve::transform in curve/projected_curve.rs.

namespace TedToolkit.Geometry;

public sealed partial class ProjectedCurve3d
{
    /// <summary>Moves the source curve and the projection into a new placement.</summary>
    /// <param name="placement">The rigid placement to apply.</param>
    /// <param name="coordinateScale">Optional finite componentwise scaling about the world origin.</param>
    /// <returns>A projected curve with the original parameter domain.</returns>
    /// <remarks>
    /// The scale applies to the source curve before placement and to projection points after placement.
    /// Projection directions follow only the rotation. This is the SolidCore placement convention.
    /// </remarks>
    /// <exception cref="ArgumentException">The placement or scale is invalid, or the mapped projection is degenerate.</exception>
    /// <exception cref="ArithmeticException">A mapped coordinate is outside the finite range.</exception>
    public ProjectedCurve3d Transform(Frame3d placement, Vector3d? coordinateScale = null)
    {
        var scale = coordinateScale ?? new Vector3d(1, 1, 1);
        if (!scale.IsFinite)
            throw new ArgumentException("The coordinate scale must be finite.", nameof(coordinateScale));
        if (!placement.Origin.IsFinite || placement.CheckAxes() != FrameAxisIssues.None)
            throw new ArgumentException("The placement must be finite and orthonormal.", nameof(placement));
        var rigid = Transform3d.FromFrame(placement);
        var scaling = new Transform3d(default, new(scale.X, 0, 0), new(0, scale.Y, 0), new(0, 0, scale.Z));
        if (rigid == Transform3d.Identity && scaling == Transform3d.Identity)
            return this;
        // The source and the projection points use different placement orders in SolidCore.
        var sourceTransform = scaling.Then(rigid);
        var pointTransform = rigid.Then(scaling);

        var origin = MapPoint(Projection.Origin);
        var axis = rigid.Transform(Projection.Axis);
        var projection = Projection.Kind switch
        {
            PlaneProjection3d.ProjectionKind.Rotation =>
                PlaneProjection3d.Rotation(origin, axis, rigid.Transform(Projection.Auxiliary)),
            PlaneProjection3d.ProjectionKind.Perspective =>
                PlaneProjection3d.Perspective(origin, axis, MapPoint(Projection.Auxiliary.AsPoint())),
            PlaneProjection3d.ProjectionKind.Oblique =>
                PlaneProjection3d.Parallel(origin, rigid.Transform(_normal), rigid.Transform(_direction)),
            PlaneProjection3d.ProjectionKind.StoredParallel => PlaneProjection3d.StoredParallel(origin, axis),
            _ => PlaneProjection3d.Parallel(origin, axis),
        };
        var source = TransformSource(SourceCurve);
        return _usesStoredAxes ? FromStoredProjection(source, projection) : new(source, projection);

        ICurve3d TransformSource(ICurve3d source) => source switch
        {
            ProjectedCurve3d projected => projected.Transform(placement, coordinateScale),
            MappedParameterCurve3d mapped =>
                new MappedParameterCurve3d(TransformSource(mapped.Source), mapped.Map.Source, mapped.Map.Target, mapped.Map.Reversed),
            _ => Brep.MapCurve(source, sourceTransform),
        };

        Point3d MapPoint(Point3d point)
        {
            var mapped = pointTransform.Transform(point);
            return mapped.IsFinite ? mapped : throw new ArithmeticException("A mapped projection point exceeds the finite range.");
        }
    }
}
