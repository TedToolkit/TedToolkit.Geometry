// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Rigid2 in solidcore/src/develop/rigid.rs.

namespace TedToolkit.Geometry;

/// <summary>An orientation-preserving rotation followed by a translation in the plane.</summary>
public readonly record struct RigidTransform2d
{
    private readonly double _cosine;
    private readonly bool _hasRotation;

    private RigidTransform2d(double cosine, double sine, Vector2d translation)
    {
        _hasRotation = cosine != 1 || sine != 0;
        _cosine = _hasRotation ? cosine : 0;
        Sine = sine;
        Translation = translation;
    }

    /// <summary>Gets the map that leaves points and vectors in place.</summary>
    public static RigidTransform2d Identity => default;
    /// <summary>Gets the cosine of the stored rotation.</summary>
    public double Cosine => _hasRotation ? _cosine : 1;
    /// <summary>Gets the sine of the stored rotation.</summary>
    public double Sine { get; }
    /// <summary>Gets the angle of rotation in radians.</summary>
    public double AngleRadians => Math.Atan2(Sine, Cosine);
    /// <summary>Gets the displacement applied after rotating.</summary>
    public Vector2d Translation { get; }

    /// <summary>Creates a counterclockwise rotation followed by the given translation.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The angle or translation is nonfinite.</exception>
    public static RigidTransform2d Create(double angleRadians, Vector2d translation = default)
    {
        if (!double.IsFinite(angleRadians))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        if (!IsFinite(translation))
            throw new ArgumentOutOfRangeException(nameof(translation));
        var (sin, cos) = Math.SinCos(angleRadians);
        return new(cos, sin, translation);
    }

    internal static RigidTransform2d Read(double cosine, double sine, Vector2d translation)
    {
        if (!(Math.Abs(double.Hypot(cosine, sine) - 1) <= 1e-9 && IsFinite(translation)))
            throw new ArgumentException("The planar transform requires a unit rotation and finite translation.");
        return new(cosine, sine, translation);
    }

    /// <summary>Creates the motion that carries one point and direction onto another.</summary>
    /// <returns>False if a direction has no usable length or a resulting coordinate is nonfinite.</returns>
    public static bool TryAlign(Point2d from, Vector2d fromDirection, Point2d to, Vector2d toDirection, out RigidTransform2d result)
    {
        result = default;
        if (!TryNormalize(fromDirection, out var f) || !TryNormalize(toDirection, out var t))
            return false;
        var rotation = new RigidTransform2d(f.Dot(t), f.Cross(t), default);
        var shift = to.OffsetFrom(rotation.Transform(from));
        if (!IsFinite(shift))
            return false;
        result = new(rotation.Cosine, rotation.Sine, shift);
        return true;
    }

    /// <summary>Applies the rotation to a vector.</summary>
    public Vector2d Transform(Vector2d vector) =>
        new(Cosine * vector.X - Sine * vector.Y, Sine * vector.X + Cosine * vector.Y);

    /// <summary>Applies the rotation and translation to a point.</summary>
    public Point2d Transform(Point2d point)
    {
        var rotated = Transform(new Vector2d(point.X, point.Y));
        return new(rotated.X + Translation.X, rotated.Y + Translation.Y);
    }

    /// <summary>Returns the motion that applies this transform followed by the next.</summary>
    public RigidTransform2d Then(RigidTransform2d next) => new(next.Cosine * Cosine - next.Sine * Sine,
        next.Sine * Cosine + next.Cosine * Sine, next.Transform(Translation) + next.Translation);

    /// <summary>Returns the inverse rigid transform.</summary>
    public RigidTransform2d Inverse()
    {
        var inverse = new RigidTransform2d(Cosine, -Sine, default);
        return new(Cosine, -Sine, -inverse.Transform(Translation));
    }

    /// <summary>Moves the profile segment while preserving its analytic or Bézier representation.</summary>
    public PlanarProfileSegment Transform(PlanarProfileSegment segment) => segment switch
    {
        ProfileLine line => new ProfileLine(Transform(line.Start), Transform(line.End)),
        ProfileArc arc => arc with { Center = Transform(arc.Center), StartAngleRadians = arc.StartAngleRadians + AngleRadians },
        ProfileConic conic => conic with { First = Transform(conic.First), Apex = Transform(conic.Apex), Last = Transform(conic.Last) },
        ProfileBezier bezier => new ProfileBezier([.. bezier.Controls.Select(Transform)]),
        _ => throw new ArgumentException("The profile segment is unsupported.", nameof(segment)),
    };

    /// <summary>Moves the loop while retaining traversal order.</summary>
    public PlanarProfileLoop Transform(PlanarProfileLoop loop) => new([.. loop.Segments.Select(Transform)]);

    /// <summary>Moves the outer boundary and all holes in their original order.</summary>
    public PlanarProfileRegion Transform(PlanarProfileRegion region) => new(Transform(region.Outer),
        region.Holes.IsDefaultOrEmpty ? [] : [.. region.Holes.Select(Transform)]);

    internal static bool TryNormalize(Vector2d vector, out Vector2d unit)
    {
        var length = double.Hypot(vector.X, vector.Y);
        unit = length > 1e-9 && double.IsFinite(length) ? new(vector.X / length, vector.Y / length) : default;
        return unit != default;
    }

    private static bool IsFinite(Vector2d vector) => double.IsFinite(vector.X) && double.IsFinite(vector.Y);
}
