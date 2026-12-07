// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the neutral charts and surface embedding in solidcore/src/develop/{chart,fold,sheet}.rs.

namespace TedToolkit.Geometry;

/// <summary>The surface chart carrying a sheet panel before development.</summary>
public abstract record SheetPanelSurface
{
    private SheetPanelSurface() { }

    /// <summary>A plane whose coordinates are lengths along two orthogonal axes.</summary>
    public sealed record Plane : SheetPanelSurface;

    /// <summary>A cylinder parameterized by axial length and then angle in radians.</summary>
    /// <param name="Radius">The authored surface radius.</param>
    /// <param name="MaterialInward">Whether positive material depth points toward the axis.</param>
    public sealed record Cylinder(double Radius, bool MaterialInward) : SheetPanelSurface;

    /// <summary>A cone parameterized by distance along a ruling from its apex and then angle in radians.</summary>
    /// <param name="HalfAngleRadians">The angle between the ruling and the axis.</param>
    /// <param name="MaterialInward">Whether positive material depth points toward the axis.</param>
    public sealed record Cone(double HalfAngleRadians, bool MaterialInward) : SheetPanelSurface;
}

/// <summary>The reason a panel's neutral chart cannot be developed.</summary>
public enum SheetPanelDevelopmentFailure
{
    /// <summary>The cylinder or its neutral radius is invalid.</summary>
    CylinderRadius,
    /// <summary>The cone's half angle is outside the open interval from zero to a quarter turn.</summary>
    ConeHalfAngle,
    /// <summary>The neutral cone reaches or passes its apex inside the supplied region.</summary>
    ConeApex,
    /// <summary>A diagonal cone segment exceeds the cubic approximation budget.</summary>
    ConeSpiral,
}

/// <summary>Reports the geometric reason a sheet panel could not be developed.</summary>
public sealed class SheetPanelDevelopmentException : InvalidOperationException
{
    internal SheetPanelDevelopmentException(SheetPanelDevelopmentFailure failure)
        : base($"The sheet panel could not be developed ({failure}).") => Failure = failure;

    /// <summary>Gets the reason development was refused.</summary>
    public SheetPanelDevelopmentFailure Failure { get; }
}

/// <summary>Maps a planar, cylindrical or conical sheet panel to its neutral surface laid flat.</summary>
public sealed partial class SheetPanelChart
{
    private readonly double _radius;
    private readonly double _shift;
    private readonly double _scale;

    /// <summary>Creates a map for one sheet panel.</summary>
    /// <param name="surface">The authored surface chart.</param>
    /// <param name="thickness">The positive, finite thickness of the sheet.</param>
    /// <remarks>The neutral surface for a roll is at mid-thickness.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The thickness is invalid.</exception>
    /// <exception cref="SheetPanelDevelopmentException">The roll radius or cone half angle is invalid.</exception>
    public SheetPanelChart(SheetPanelSurface surface, double thickness)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!(thickness > 0 && double.IsFinite(thickness)))
            throw new ArgumentOutOfRangeException(nameof(thickness));
        Surface = surface;
        Thickness = thickness;
        switch (surface)
        {
            case SheetPanelSurface.Cylinder cylinder:
                _radius = cylinder.Radius + (cylinder.MaterialInward ? -.5 : .5) * thickness;
                if (!(cylinder.Radius > 0 && _radius > 0 && double.IsFinite(_radius)))
                    throw new SheetPanelDevelopmentException(SheetPanelDevelopmentFailure.CylinderRadius);
                break;
            case SheetPanelSurface.Cone cone:
                if (!(cone.HalfAngleRadians > 0 && cone.HalfAngleRadians < Math.PI / 2))
                    throw new SheetPanelDevelopmentException(SheetPanelDevelopmentFailure.ConeHalfAngle);
                _shift = (cone.MaterialInward ? -.5 : .5) * thickness / Math.Tan(cone.HalfAngleRadians);
                _scale = Math.Sin(cone.HalfAngleRadians);
                if (!double.IsFinite(_shift))
                    throw new ArithmeticException("The neutral cone shift exceeds available precision.");
                break;
        }
    }

    /// <summary>Gets the authored panel surface.</summary>
    public SheetPanelSurface Surface { get; }

    /// <summary>Gets the thickness used to place the neutral surface.</summary>
    public double Thickness { get; }

    /// <summary>Evaluates a surface coordinate on the neutral panel laid flat.</summary>
    /// <param name="parameters">The authored panel parameters.</param>
    /// <returns>The point in the panel's flat frame.</returns>
    public Point2d FlattenPoint(Point2d parameters) => RequireFinite(Surface switch
    {
        SheetPanelSurface.Cylinder => new(parameters.X, parameters.Y * _radius),
        SheetPanelSurface.Cone => Polar(parameters.X + _shift, parameters.Y * _scale),
        _ => parameters,
    });

    /// <summary>Inverts a position on the flat neutral panel.</summary>
    /// <param name="point">The position in the panel's flat frame.</param>
    /// <param name="nearAngle">For a cone, the preferred source angle used to choose the inverse branch.</param>
    /// <returns>The recovered coordinates on the authored panel.</returns>
    public Point2d GetParameters(Point2d point, double nearAngle = 0)
    {
        if (Surface is SheetPanelSurface.Cone)
        {
            var angle = Math.Atan2(point.Y, point.X);
            var turns = Math.Round((nearAngle * _scale - angle) / Math.Tau, MidpointRounding.AwayFromZero);
            return RequireFinite(new(double.Hypot(point.X, point.Y) - _shift, (angle + turns * Math.Tau) / _scale));
        }
        return RequireFinite(Surface is SheetPanelSurface.Cylinder ? new(point.X, point.Y / _radius) : point);
    }

    /// <summary>Maps a parameter direction to a unit direction in the flat frame.</summary>
    /// <param name="parameters">The source location at which to map the direction.</param>
    /// <param name="direction">The direction in the original parameter chart.</param>
    /// <param name="flattened">The unit direction on success.</param>
    /// <returns>Whether the flat direction has a finite length greater than 10⁻⁹.</returns>
    public bool TryFlattenDirection(Point2d parameters, Vector2d direction, out Vector2d flattened)
    {
        var mapped = direction;
        if (Surface is SheetPanelSurface.Cylinder)
            mapped = new(direction.X, direction.Y * _radius);
        else if (Surface is SheetPanelSurface.Cone)
        {
            var travel = (parameters.X + _shift) * _scale * direction.Y;
            var (sin, cos) = Math.SinCos(parameters.Y * _scale);
            mapped = new(cos * direction.X - sin * travel, sin * direction.X + cos * travel);
        }
        var length = double.Hypot(mapped.X, mapped.Y);
        flattened = length > 1e-9 && double.IsFinite(length) ? new(mapped.X / length, mapped.Y / length) : default;
        return flattened != default;
    }

    /// <summary>Evaluates the panel in three dimensions at the given depth into the material.</summary>
    /// <param name="parameters">The authored chart parameters.</param>
    /// <param name="depth">The signed material depth, with zero at the authored surface.</param>
    /// <param name="frame">The rigid placement of the panel's authored chart.</param>
    /// <returns>The placed spatial point.</returns>
    public Point3d Evaluate(Point2d parameters, double depth = 0, Frame3d frame = default)
    {
        Point3d local;
        switch (Surface)
        {
            case SheetPanelSurface.Cylinder cylinder:
            {
                var sign = cylinder.MaterialInward ? 1d : -1d;
                var radial = Polar(cylinder.Radius - sign * depth, sign * parameters.Y);
                local = new(radial.X, radial.Y, parameters.X);
                break;
            }
            case SheetPanelSurface.Cone cone:
            {
                var sign = cone.MaterialInward ? 1d : -1d;
                var (sin, cos) = Math.SinCos(cone.HalfAngleRadians);
                var radial = Polar(parameters.X * sin - sign * depth * cos, sign * parameters.Y);
                local = new(radial.X, radial.Y, parameters.X * cos + sign * depth * sin);
                break;
            }
            default:
                local = new(parameters.X, parameters.Y, depth);
                break;
        }
        var point = frame.ToWorld(local);
        return point.IsFinite ? point : throw new ArithmeticException("The panel point exceeds available precision.");
    }

    internal bool TryGetSpatialAnchor(Point2d parameters, Vector2d direction, out Frame3d frame)
    {
        var normal = new Vector3d(0, 0, 1);
        var tangent = new Vector3d(direction.X, direction.Y, 0);
        switch (Surface)
        {
            case SheetPanelSurface.Cylinder cylinder:
            {
                var sign = cylinder.MaterialInward ? 1d : -1d;
                var (sin, cos) = Math.SinCos(parameters.Y);
                normal = new(-sign * cos, -sin, 0);
                var across = cylinder.Radius * direction.Y;
                tangent = new(-sin * across, sign * cos * across, direction.X);
                break;
            }
            case SheetPanelSurface.Cone cone:
            {
                var sign = cone.MaterialInward ? 1d : -1d;
                var (sin, cos) = Math.SinCos(parameters.Y);
                var (slope, axial) = Math.SinCos(cone.HalfAngleRadians);
                normal = new(-sign * axial * cos, -axial * sin, sign * slope);
                var along = direction.X * slope;
                var across = parameters.X * slope * direction.Y;
                tangent = new(cos * along - sin * across, sign * (sin * along + cos * across), direction.X * axial);
                break;
            }
        }
        frame = default;
        return tangent.TryUnitize(out var unit) && Math.Abs(unit.Dot(normal)) <= 1e-9 &&
            Frame3d.TryReadOrthonormalAxes(Evaluate(parameters), unit, normal, out frame);
    }

    private static Point2d Polar(double radius, double angle)
    {
        var (sin, cos) = Math.SinCos(angle);
        return new(radius * cos, radius * sin);
    }

    private static Point2d RequireFinite(Point2d point) => double.IsFinite(point.X) && double.IsFinite(point.Y) ? point :
        throw new ArithmeticException("The sheet panel coordinate exceeds available precision.");
}
