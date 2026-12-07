// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/surface/{face_pair,face_pair_cylinder}.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Two planar supports facing across material.</summary>
/// <param name="Thickness">The distance along the first plane's normal.</param>
/// <param name="MidPlane">The halfway plane with its unit normal toward the first plane.</param>
public readonly record struct PlanarWallPair(double Thickness, Plane3d MidPlane);

/// <summary>Two opposed planar supports meeting at a draft angle.</summary>
/// <param name="AngleRadians">The positive angle between the planes, in radians.</param>
/// <param name="Bisector">The bisector frame whose X axis follows the intersection and whose normal points toward the first plane.</param>
public readonly record struct DraftedWallPair(double AngleRadians, Frame3d Bisector);

/// <summary>A cylindrical support with the material side of its face.</summary>
/// <param name="Support">The face's cylinder.</param>
/// <param name="MaterialTowardAxis">Whether the solid is on the axis side of the cylindrical face.</param>
public readonly record struct OrientedCylinderFace(AnalyticSurfaceDefinition.Cylinder Support, bool MaterialTowardAxis);

/// <summary>Two cylindrical supports facing across material.</summary>
/// <param name="Thickness">The difference between the outer and inner radii.</param>
/// <param name="MidCylinder">The halfway cylinder, with the first cylinder's axis origin and unit direction.</param>
public readonly record struct CylindricalWallPair(double Thickness, AnalyticSurfaceDefinition.Cylinder MidCylinder);

/// <summary>Measures the geometry between opposed planar or cylindrical face supports.</summary>
public static class FacePairQueries
{
    private const double DefaultDistanceTolerance = 1e-5;
    private const double DefaultAngleTolerance = Math.PI / 360;
    private const double EffectiveZeroSquared = 1e-24;
    private const int MaximumPoints = 1_000_000;

    /// <summary>Gets the thickness and halfway plane of opposed supports bounding material, or null if they do not pair.</summary>
    /// <exception cref="ArgumentException">Either plane is invalid or its unit normal cannot be found.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    public static PlanarWallPair? FindPlanarWall(Plane3d first, Plane3d second,
        double distanceTolerance = DefaultDistanceTolerance, double angleToleranceRadians = DefaultAngleTolerance)
    {
        CheckDistanceTolerance(distanceTolerance);
        var sineTolerance = GetSineTolerance(angleToleranceRadians);
        var a = ReadPlaneNormal(first, nameof(first), scaled: false);
        var b = ReadPlaneNormal(second, nameof(second), scaled: false);
        var dot = a.Dot(b);
        if (dot >= 0 || a.Cross(b).Length > sineTolerance)
            return null;
        var thickness = first.Origin.GetSignedProjection(second.Origin, b) / dot;
        if (thickness <= distanceTolerance)
            return null;
        var origin = first.Origin.Along(a, -thickness * .5);
        if (!origin.IsFinite)
            throw new ArgumentException("The halfway plane's origin is outside the finite range.");
        return new(thickness, new(origin, a));
    }

    /// <summary>Gets the bisector of opposed planes tilted past the angular tolerance, or null when no such draft exists.</summary>
    /// <exception cref="ArgumentException">Either plane is invalid or the bisector cannot be represented.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angular tolerance is invalid.</exception>
    public static DraftedWallPair? FindDraftedWall(Plane3d first, Plane3d second, double angleToleranceRadians = DefaultAngleTolerance) =>
        ReadDraft(first, second, angleToleranceRadians, out _, out _);

    /// <summary>Measures signed thickness along the bisector normal through each point. Negative values describe an air gap.</summary>
    /// <exception cref="ArgumentException">The planes do not form a draft, a plane or point is invalid, or a thickness is outside the finite range.</exception>
    /// <exception cref="ArgumentOutOfRangeException">More than one million points were supplied or the angular tolerance is invalid.</exception>
    public static ImmutableArray<double> GetDraftedThickness(Plane3d first, Plane3d second, ReadOnlySpan<Point3d> points,
        double angleToleranceRadians = DefaultAngleTolerance)
    {
        if (points.Length > MaximumPoints)
            throw new ArgumentOutOfRangeException(nameof(points));
        var draft = ReadDraft(first, second, angleToleranceRadians, out var a, out var b) ??
            throw new ArgumentException("The planes do not form a drafted wall.");
        var cosine = draft.Bisector.ZAxis.Dot(a);
        var result = ImmutableArray.CreateBuilder<double>(points.Length);
        foreach (var point in points)
        {
            var thickness = -(point.GetSignedProjection(first.Origin, a) + point.GetSignedProjection(second.Origin, b)) / cosine;
            if (!double.IsFinite(thickness))
                throw new ArgumentException("The point or its thickness is outside the finite range.", nameof(points));
            result.Add(thickness);
        }
        return result.MoveToImmutable();
    }

    /// <summary>Gets the gradient of signed thickness, tangent to the draft's bisector and pointing toward increasing thickness.</summary>
    /// <exception cref="ArgumentException">The planes do not form a draft or cannot be read.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angular tolerance is invalid.</exception>
    public static Vector3d GetDraftedThicknessGradient(Plane3d first, Plane3d second, double angleToleranceRadians = DefaultAngleTolerance)
    {
        var draft = ReadDraft(first, second, angleToleranceRadians, out var a, out var b) ??
            throw new ArgumentException("The planes do not form a drafted wall.");
        return a.Add(b).Scale(-1 / draft.Bisector.ZAxis.Dot(a));
    }

    /// <summary>Estimates the contact allowance of a drafted wall as half its greatest thickness times the draft angle in radians.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The thickness or angle is negative or nonfinite.</exception>
    public static double GetDraftedContactOffset(double maximumThickness, double angleRadians)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(maximumThickness);
        ArgumentOutOfRangeException.ThrowIfNegative(angleRadians);
        if (!double.IsFinite(maximumThickness))
            throw new ArgumentOutOfRangeException(nameof(maximumThickness));
        if (!double.IsFinite(angleRadians))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        return maximumThickness * angleRadians * .5;
    }

    /// <summary>Moves the plane behind itself along its unit normal. A negative distance moves it forward.</summary>
    /// <exception cref="ArgumentException">The plane, distance, or resulting origin is invalid.</exception>
    public static Plane3d Inset(Plane3d plane, double distance)
    {
        var normal = ReadPlaneNormal(plane, nameof(plane), scaled: true);
        var origin = plane.Origin.Along(normal, -distance);
        if (!origin.IsFinite)
            throw new ArgumentException("The inset plane's origin is outside the finite range.", nameof(distance));
        return new(origin, normal);
    }

    /// <summary>Gets the thickness and halfway cylinder when the two supports bound a tube wall, or null when they do not pair.</summary>
    /// <exception cref="ArgumentException">Either cylinder is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is invalid.</exception>
    public static CylindricalWallPair? FindCylindricalWall(OrientedCylinderFace first, OrientedCylinderFace second,
        double distanceTolerance = DefaultDistanceTolerance, double angleToleranceRadians = DefaultAngleTolerance)
    {
        CheckDistanceTolerance(distanceTolerance);
        var sineTolerance = GetSineTolerance(angleToleranceRadians);
        var a = ReadCylinder(first, nameof(first));
        var b = ReadCylinder(second, nameof(second));
        var ua = ReadAxis(a.Origin, a.Axis, nameof(first));
        var ub = ReadAxis(b.Origin, b.Axis, nameof(second));
        if (ua.Cross(ub).Length > sineTolerance || a.Origin.OffsetFrom(b.Origin).Cross(ub).Length > distanceTolerance ||
            first.MaterialTowardAxis == second.MaterialTowardAxis)
            return null;

        var (outer, inner) = first.MaterialTowardAxis ? (a, b) : (b, a);
        var thickness = outer.Radius - inner.Radius;
        return thickness <= distanceTolerance ? null : new(thickness, new(a.Origin, ua, inner.Radius + thickness * .5));
    }

    /// <summary>Determines whether the material lies toward the cylinder axis from a face point with the given outward normal.</summary>
    /// <exception cref="ArgumentException">The axis, face point or normal is invalid, or the point lies on the axis.</exception>
    public static bool IsMaterialTowardAxis(Point3d axisOrigin, Vector3d axis, Point3d point, Vector3d outward)
    {
        var unit = ReadAxis(axisOrigin, axis, nameof(axis));
        if (!outward.IsFinite || outward.LengthSquared < EffectiveZeroSquared)
            throw new ArgumentException("The face normal must be finite and nonzero.", nameof(outward));
        var radial = point.OffsetFrom(axisOrigin);
        radial = radial.Subtract(unit.Scale(radial.Dot(unit)));
        if (!radial.IsFinite || radial.LengthSquared < EffectiveZeroSquared)
            throw new ArgumentException("The point must give a finite direction away from the axis.", nameof(point));
        return outward.Dot(radial) > 0;
    }

    /// <summary>Gets both axial directions followed by both circumferential directions when the supplied tangent determines them.</summary>
    /// <exception cref="ArgumentException">Either direction is nonfinite or the axis cannot be normalized.</exception>
    public static ImmutableArray<Vector3d> GetCylinderDirections(Vector3d axis, Vector3d tangent)
    {
        var unit = ReadAxis(default, axis, nameof(axis));
        if (!tangent.IsFinite)
            throw new ArgumentException("The tangent must be finite.", nameof(tangent));
        if (!tangent.TryNormalizeDirection(out var along))
            return [unit, unit.Scale(-1)];
        var round = along.Subtract(unit.Scale(along.Dot(unit)));
        if (round.Length <= 1e-9 || !round.TryUnitize(out var across))
            return [unit, unit.Scale(-1)];
        return [unit, unit.Scale(-1), across, across.Scale(-1)];
    }

    /// <summary>Projects the source axial range into the target axis's distance coordinates, with endpoints ordered by value.</summary>
    /// <exception cref="ArgumentException">Either axis or the range is invalid, or the projected endpoints are nonfinite.</exception>
    public static ParameterInterval ProjectAxialRange(Point3d targetOrigin, Vector3d targetAxis, Point3d sourceOrigin, Vector3d sourceAxis,
        ParameterInterval sourceRange)
    {
        var a = ReadAxis(targetOrigin, targetAxis, nameof(targetAxis));
        var b = ReadAxis(sourceOrigin, sourceAxis, nameof(sourceAxis));
        var shift = sourceOrigin.GetSignedProjection(targetOrigin, a);
        var turn = b.Dot(a);
        var first = shift + sourceRange.Min * turn;
        var last = shift + sourceRange.Max * turn;
        if (sourceRange.IsInitial || !double.IsFinite(first) || !double.IsFinite(last))
            throw new ArgumentException("The source range and its projected endpoints must be finite.", nameof(sourceRange));
        return new(first, last);
    }

    private static DraftedWallPair? ReadDraft(Plane3d first, Plane3d second, double angleToleranceRadians,
        out Vector3d a, out Vector3d b)
    {
        var sineTolerance = GetSineTolerance(angleToleranceRadians);
        a = ReadPlaneNormal(first, nameof(first), scaled: true);
        b = ReadPlaneNormal(second, nameof(second), scaled: true);
        var cross = a.Cross(b);
        var sine = cross.Length;
        var dot = a.Dot(b);
        if (dot >= 0 || sine <= sineTolerance)
            return null;

        var difference = a.Subtract(b);
        if (!difference.TryUnitize(out var normal) || !cross.TryUnitize(out var x))
            throw new ArgumentException("The drafted wall's bisector directions could not be normalized.");
        var height = first.Origin.GetSignedProjection(second.Origin, b) / difference.Length;
        var origin = first.Origin.Along(normal, height);
        if (!Frame3d.TryReadOrthonormalAxes(origin, x, normal.Cross(x), out var bisector))
            throw new ArgumentException("The drafted wall's bisector could not be represented.");
        return new(Math.Atan2(sine, -dot), bisector);
    }

    private static Vector3d ReadPlaneNormal(Plane3d plane, string parameter, bool scaled)
    {
        if (plane.Origin.IsFinite &&
            (plane.Normal.TryUnitize(out var unit) || scaled && plane.Normal.TryNormalizeDirection(out unit)))
            return unit;
        throw new ArgumentException("The plane must have a finite origin and a normal that can be normalized.", parameter);
    }

    private static AnalyticSurfaceDefinition.Cylinder ReadCylinder(OrientedCylinderFace face, string parameter)
    {
        if (face.Support is { } cylinder && double.IsFinite(cylinder.Radius) && cylinder.Radius > 0)
            return cylinder;
        throw new ArgumentException("The cylinder must have a finite positive radius.", parameter);
    }

    private static Vector3d ReadAxis(Point3d origin, Vector3d axis, string parameter)
    {
        if (origin.IsFinite && axis.TryUnitize(out var unit))
            return unit;
        throw new ArgumentException("The axis must have a finite origin and a direction that can be normalized.", parameter);
    }

    private static void CheckDistanceTolerance(double distanceTolerance)
    {
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
    }

    private static double GetSineTolerance(double angleToleranceRadians)
    {
        if (!(angleToleranceRadians >= 0 && angleToleranceRadians < Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(angleToleranceRadians));
        return Math.Sin(angleToleranceRadians);
    }
}
