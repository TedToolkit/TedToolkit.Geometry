// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmPseudoBox::ProjectToPlane and the projection routines in SmVector3d.h, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct PseudoBox3d
{
    /// <summary>Tests separation after parallel projection onto the world plane through zero.</summary>
    public bool IsDisjointFrom(PseudoBox3d other, Vector3d projectionNormal) =>
        IsProjectedDisjointFrom(other, PlaneProjection3d.Parallel(default, projectionNormal));

    /// <summary>Tests separation after applying the same projection to both boxes.</summary>
    /// <returns>False if the projections overlap or either projection cannot be computed.</returns>
    public bool IsProjectedDisjointFrom(PseudoBox3d other, PlaneProjection3d projection) =>
        TryProjectToPlane(projection, out var first) && other.TryProjectToPlane(projection, out var second) &&
        first.IsDisjointFrom(second);

    /// <summary>Projects the box using SMLib's parallel, perspective, or rotational basis selection.</summary>
    /// <remarks>The pinned procedure projects the corner samples along the supplied unit direction in every mode. An explicit oblique direction is unsupported.</remarks>
    public bool TryProjectToPlane(PlaneProjection3d projection, out PseudoBox3d box)
    {
        box = Empty;
        if (projection.Kind == PlaneProjection3d.ProjectionKind.Oblique || !projection.Origin.IsFinite || !IsUnitLength(projection.Axis) ||
            (projection.Kind == PlaneProjection3d.ProjectionKind.Rotation && !IsUnitLength(projection.Auxiliary)))
            return false;

        Span<(Vector3d Vector, double Length)> projected = stackalloc (Vector3d, double)[3];
        for (var i = 0; i < projected.Length; i++)
        {
            var vector = projection.ProjectVectorCore(projection.Origin, GetBasis(i));
            var length = Math.Sqrt(vector.LengthSquared) * GetInterval(i).Length;
            if (!double.IsFinite(length))
                return false;

            // Prefer the first native axis for ties between projected lengths.
            var position = i;
            while (position > 0 && length > projected[position - 1].Length)
            {
                projected[position] = projected[position - 1];
                position--;
            }
            projected[position] = (vector, length);
        }

        if (projected[0].Length >= EffectiveZero && !TryChooseProjectionBasis(projected, projection, out box))
            return false;

        Span<Point3d> corners = stackalloc Point3d[8];
        CopyCorners(corners);
        for (var i = 0; i < corners.Length; i++)
        {
            corners[i] = ProjectPoint(corners[i], projection.Origin, projection.Axis);
            if (!corners[i].IsFinite || !box.TryInvertAbsolute(corners[i], out var local))
            {
                box = Empty;
                return false;
            }
            box = box.WithIntervals(box.Intervals.Include(local));
        }

        if (projection.Kind == PlaneProjection3d.ProjectionKind.Rotation)
            box = IncludeRotationalExtrema(box, corners, projection);
        return true;
    }

    private static bool TryChooseProjectionBasis(
        ReadOnlySpan<(Vector3d Vector, double Length)> projected, PlaneProjection3d projection, out PseudoBox3d box)
    {
        var first = projected[0].Vector;
        for (var i = 1; i < projected.Length; i++)
        {
            var second = projected[i].Vector;
            var cross = first.Cross(second);
            if (cross.LengthSquared > EffectiveZero * EffectiveZero)
            {
                first.TryUnitize(out var unitFirst);
                second.TryUnitize(out var unitSecond);
                cross.TryUnitize(out var normal);
                return Empty.TryWithBasis(unitFirst, unitSecond, normal, out box);
            }
        }

        var reference = projection.Kind == PlaneProjection3d.ProjectionKind.Rotation
            ? (first.Cross(projection.Axis).LengthSquared > first.Cross(projection.Auxiliary).LengthSquared
                ? projection.Axis : projection.Auxiliary)
            : first.Cross(projection.Axis);
        if (!Frame3d.TryCreateAxes(first, reference, out var x, out var y, out var z))
        {
            box = Empty;
            return false;
        }
        box = new(x, y, z, Bounds3d.Empty, orthogonal: true);
        return true;
    }

    private static Point3d ProjectPoint(Point3d point, Point3d origin, Vector3d unitNormal) =>
        point.Along(unitNormal, -point.OffsetFrom(origin).Dot(unitNormal));

    private static PseudoBox3d IncludeRotationalExtrema(PseudoBox3d box, ReadOnlySpan<Point3d> corners, PlaneProjection3d projection)
    {
        var unitAxis = projection.Axis;
        for (var edge = 0; edge < 12; edge++)
        {
            var start = corners[edge % 8];
            var endIndex = edge < 8 ? edge / 4 * 4 + (edge + 1) % 4 : edge - 4;
            var end = corners[endIndex];
            var displacement = end.OffsetFrom(start);
            var relative = start.OffsetFrom(projection.Origin);
            var transverse = relative.Subtract(unitAxis.Scale(relative.Dot(unitAxis)));
            var axialStep = displacement.Dot(unitAxis);
            var transverseStep = displacement.Subtract(unitAxis.Scale(axialStep));
            var radialSlope = transverseStep.LengthSquared;
            var radial = transverse.Dot(transverseStep);

            for (var axis = 0; axis < 2; axis++)
            {
                // The signed radial derivative numerator is linear along the edge.
                // Its square and the squared radial distance give the native quadratic.
                var basis = box.GetBasis(axis);
                var alongProjectionX = basis.Dot(projection.Auxiliary);
                var alongUnitAxis = basis.Dot(unitAxis);
                var radialScale = alongProjectionX * alongProjectionX;
                var axialScale = axialStep * axialStep * alongUnitAxis * alongUnitAxis;
                var constant = radialScale * radial * radial - axialScale * transverse.LengthSquared;
                var linear = radialScale * (2 * radial * radialSlope) - axialScale * (2 * radial);
                var quadratic = radialScale * radialSlope * radialSlope - axialScale * radialSlope;
                var zero = EffectiveZero * (1 + Math.Max(quadratic, Math.Max(linear, constant)));
                var (count, first, second) = PolynomialRoots.SolveQuadratic(constant, linear, quadratic, zero);
                if (count > 0)
                    IncludeRoot(ref box, start, end, projection, first);
                if (count > 1 && Math.Abs(first - second) > EffectiveZero)
                    IncludeRoot(ref box, start, end, projection, second);
            }
        }
        return box;
    }

    private static void IncludeRoot(ref PseudoBox3d box, Point3d start, Point3d end, PlaneProjection3d projection, double parameter)
    {
        if (!(EffectiveZero < parameter && parameter < 1 - EffectiveZero))
            return;

        var world = start.OffsetFrom(default).Scale(1 - parameter).Add(end.OffsetFrom(default).Scale(parameter)).AsPoint();
        var projected = ProjectPoint(world, projection.Origin, projection.Axis);
        box = box.Include(projected);
    }
}
