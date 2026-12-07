// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Bent and Wrap in solidcore/src/develop/fold.rs.

namespace TedToolkit.Geometry;

/// <summary>A position along the bend and its angular coordinate from the first tangent.</summary>
public readonly record struct SheetBendParameters(double Along, double AngleRadians);

/// <summary>The flat position and depth corresponding to a point in a folded bend.</summary>
public readonly record struct SheetBendLocation(Point2d FlatPoint, double Depth, Vector3d MaterialDirection);

/// <summary>A bend in space and the map from its neutral flat band to its folded material.</summary>
public sealed class FoldedSheetBend
{
    private readonly Frame3d _frame;
    private readonly BendWrap _wrap;
    private readonly Point2d _flatOrigin;

    internal FoldedSheetBend(Frame3d frame, BendWrap wrap, double angleRadians, Point2d flatOrigin, Vector2d flatDirection)
    {
        _frame = frame;
        _wrap = wrap;
        _flatOrigin = flatOrigin;
        AngleRadians = angleRadians;
        FlatDirection = flatDirection;
    }

    /// <summary>Gets the positive turn from the first tangent to the second, in radians.</summary>
    public double AngleRadians { get; }

    /// <summary>Gets the unit direction along the joint in the flat sheet.</summary>
    public Vector2d FlatDirection { get; }

    /// <summary>Gets the spatial bend axis oriented from the first panel toward the second by a positive turn.</summary>
    public Line3d Axis => new(_frame.ToWorld(new Point3d(0, _wrap.Sign * _wrap.Radius, -_wrap.Setback)),
        _frame.XAxis.Scale(-_wrap.Sign));

    /// <summary>Converts a flat point to the joint coordinate and angle at which it folds.</summary>
    public SheetBendParameters GetParameters(Point2d flatPoint)
    {
        var relative = flatPoint.OffsetFrom(_flatOrigin);
        var across = relative.Dot(Across) + _wrap.Setback;
        return new(relative.Dot(FlatDirection), _wrap.NeutralRadius > 0 ? across / _wrap.NeutralRadius : 0);
    }

    /// <summary>Evaluates a flat point at a signed depth into the folded material.</summary>
    public Point3d Evaluate(Point2d flatPoint, double depth = 0)
    {
        var coordinates = GetParameters(flatPoint);
        return EvaluateAt(coordinates.Along, coordinates.AngleRadians, depth);
    }

    /// <summary>Evaluates the bend at the given position along its joint, angle, and material depth.</summary>
    /// <exception cref="ArithmeticException">The spatial point exceeds available precision.</exception>
    public Point3d EvaluateAt(double along, double angleRadians, double depth = 0)
    {
        var point = _frame.ToWorld(_wrap.Evaluate(along, angleRadians, depth));
        return point.IsFinite ? point : throw new ArithmeticException("The folded bend point exceeds available precision.");
    }

    /// <summary>Recovers a flat point, material depth and inward direction from a spatial point.</summary>
    /// <remarks>The angle is the principal angle around the bend axis. A point on the axis has no inverse.</remarks>
    public bool TryUnwrap(Point3d point, out SheetBendLocation result)
    {
        result = default;
        var local = _frame.ToLocal(point);
        var x = _wrap.Radius - _wrap.Sign * local.Y;
        var y = local.Z + _wrap.Setback;
        var radius = double.Hypot(x, y);
        if (!(radius > 0 && double.IsFinite(radius) && local.IsFinite))
            return false;
        var angle = Math.Atan2(y, x);
        var flat = _flatOrigin.Along(FlatDirection, local.X).Along(Across, angle * _wrap.NeutralRadius - _wrap.Setback);
        var depth = (_wrap.Radius - radius) * _wrap.Sign;
        if (!(double.IsFinite(flat.X) && double.IsFinite(flat.Y) && double.IsFinite(depth)))
            return false;
        var (sin, cos) = Math.SinCos(angle);
        var normal = _frame.ToWorld(new Vector3d(0, cos, -_wrap.Sign * sin));
        result = new(flat, depth, normal);
        return true;
    }

    private Vector2d Across => new(FlatDirection.Y, -FlatDirection.X);
}

internal readonly record struct BendWrap(double Sign, double Radius, double Setback, double NeutralRadius)
{
    internal static BendWrap Create(SheetConnection.Bend bend, double thickness, double kFactor) =>
        new(bend.TowardMaterial ? 1 : -1, bend.InsideRadius + (bend.TowardMaterial ? thickness : 0),
            bend.GetSetback(thickness), bend.InsideRadius + kFactor * thickness);

    internal Point3d Evaluate(double along, double angle, double depth)
    {
        var radius = Radius - Sign * depth;
        var (sin, cos) = Math.SinCos(angle);
        return new(along, Sign * (Radius - radius * cos), radius * sin - Setback);
    }

    internal Frame3d Across(double angle)
    {
        var (sin, cos) = Math.SinCos(angle);
        var turn = new Vector3d(0, Sign * sin, cos);
        var up = new Vector3d(0, cos, -Sign * sin);
        var origin = Evaluate(0, angle, 0).Along(turn, -Setback);
        if (!Frame3d.TryReadOrthonormalAxes(origin, new(1, 0, 0), up, out var frame))
            throw new ArithmeticException("The bent anchor frame exceeds available precision.");
        return frame;
    }
}
