// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmPolarBox.h and SmPolarBox.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>An immutable angular enclosure of directions on the unit sphere.</summary>
/// <remarks>The default value is empty. Angles are expressed in radians.</remarks>
public readonly partial record struct PolarBox3d
{
    private const double EffectiveZero = 1e-12;
    private const double SquaredZero = 1e-24;
    private const double ArcTolerance = 1e-6;
    private const double AngularTolerance = 1e-4 * Math.PI / 180;
    private readonly Vector3d _pole;
    private readonly Vector3d _firstAxis;
    private readonly Vector3d _secondAxis;

    private PolarBox3d(PolarBoxKind kind, Bounds2d angleBounds, Vector3d pole, Vector3d firstAxis, Vector3d secondAxis)
    {
        Kind = kind;
        AngleBounds = angleBounds;
        _pole = pole;
        _firstAxis = firstAxis;
        _secondAxis = secondAxis;
    }

    /// <summary>Creates an enclosure from one direction. Effectively zero directions produce an empty enclosure.</summary>
    /// <exception cref="ArgumentException">The squared length of <paramref name="direction"/> is non-finite.</exception>
    public PolarBox3d(Vector3d direction) => this = Empty.Include(direction);

    /// <summary>Gets the enclosure with no directions.</summary>
    public static PolarBox3d Empty => default;

    /// <summary>Gets the classification of the enclosure.</summary>
    public PolarBoxKind Kind { get; }

    /// <summary>Gets the angular domain when <see cref="HasAngularBounds"/> is true.</summary>
    public Bounds2d AngleBounds { get; }

    /// <summary>Gets whether this enclosure has a basis and a finite angular domain.</summary>
    public bool HasAngularBounds => Kind is not (PolarBoxKind.Empty or PolarBoxKind.Unbounded);

    /// <summary>Gets whether this enclosure is initialized and its angular projection passes the round-trip check.</summary>
    public bool IsValid => Kind != PolarBoxKind.Empty && HasConsistentProjection();

    /// <summary>Gets the size of the footprint on the unit sphere in steradians.</summary>
    public double SolidAngle
    {
        get
        {
            if (Kind == PolarBoxKind.Unbounded)
                return 4 * Math.PI;
            if (Kind != PolarBoxKind.Region)
                return 0;

            var min = AngleBounds.Min;
            var max = AngleBounds.Max;
            var uMin = _pole.Scale(-Math.Sin(min.X)).Subtract(_secondAxis.Scale(Math.Cos(min.X)));
            var uMax = _pole.Scale(-Math.Sin(max.X)).Subtract(_secondAxis.Scale(Math.Cos(max.X)));
            var vMin = _pole.Scale(-Math.Sin(min.Y)).Add(_firstAxis.Scale(Math.Cos(min.Y)));
            var vMax = _pole.Scale(-Math.Sin(max.Y)).Add(_firstAxis.Scale(Math.Cos(max.Y)));

            return 2 * Math.PI - uMin.AngleTo(vMin) - uMin.AngleTo(vMax.Scale(-1))
                - uMax.AngleTo(vMax) - uMax.AngleTo(vMin.Scale(-1));
        }
    }

    /// <summary>Gets the number of boundary directions supplied by <see cref="CopyBoundaryDirections"/>.</summary>
    public int BoundaryDirectionCount => Kind switch
    {
        PolarBoxKind.Point or PolarBoxKind.PointWithBasis => 1,
        PolarBoxKind.Arc => 2,
        PolarBoxKind.Region => 4,
        _ => 0,
    };

    /// <summary>Gets the pole and the positive rotation axes of the first and second angular coordinates.</summary>
    /// <returns>Whether the enclosure defines a basis. The outputs are zero when it does not.</returns>
    public bool TryGetBasis(out Vector3d pole, out Vector3d firstAxis, out Vector3d secondAxis)
    {
        pole = HasAngularBounds ? _pole : default;
        firstAxis = HasAngularBounds ? _firstAxis : default;
        secondAxis = HasAngularBounds ? _secondAxis : default;
        return HasAngularBounds;
    }

    /// <summary>Returns the enclosure after including a direction.</summary>
    /// <param name="direction">The direction to include. Effectively zero directions are ignored.</param>
    /// <param name="secondAxis">An optional unit axis used to seed the basis on the first effective inclusion.</param>
    /// <exception cref="ArgumentException">
    /// The direction has a non-finite squared length, or an axis used to seed the basis is non-finite or non-unit.
    /// </exception>
    public PolarBox3d Include(Vector3d direction, Vector3d? secondAxis = null)
    {
        var squaredLength = direction.LengthSquared;
        if (!double.IsFinite(squaredLength))
            throw new ArgumentException("The direction must have a finite squared length.", nameof(direction));
        if (squaredLength < SquaredZero || Kind == PolarBoxKind.Unbounded)
            return this;
        if (Kind == PolarBoxKind.Empty)
            return Seed(direction, secondAxis);

        var dot = _pole.Dot(direction);
        if (Kind is PolarBoxKind.Point or PolarBoxKind.PointWithBasis)
        {
            var cross = direction.Cross(_pole);
            if (cross.LengthSquared < SquaredZero)
                return dot < EffectiveZero ? WithKind(PolarBoxKind.Unbounded, AngleBounds) : this;

            var box = this;
            if (Kind == PolarBoxKind.Point)
            {
                cross.TryUnitize(out var first);
                _pole.Cross(first).TryUnitize(out var second);
                box = new(Kind, AngleBounds, _pole, first, second);
            }

            return dot < EffectiveZero
                ? box.WithKind(PolarBoxKind.Unbounded, box.AngleBounds)
                : box.IncludeAngles(box.Project(direction));
        }

        var tolerance = Kind == PolarBoxKind.Region ? EffectiveZero * (1.0 + direction.MaximumMagnitude) : EffectiveZero;
        return dot < tolerance ? WithKind(PolarBoxKind.Unbounded, AngleBounds) : IncludeAngles(Project(direction));
    }

    /// <summary>
    /// Projects a vector to signed angles about the basis axes. A vanishing plane projection has angle zero.
    /// Angles may lie outside the enclosure.
    /// </summary>
    /// <returns>Whether the enclosure has a basis and the input has finite squared length.</returns>
    public bool TryProject(Vector3d direction, out Point2d angles)
    {
        angles = default;
        if (!HasAngularBounds || !double.IsFinite(direction.LengthSquared))
            return false;
        angles = Project(direction);
        return true;
    }

    /// <summary>
    /// Evaluates a unit direction at clamped normalized coordinates.
    /// Returns the zero vector when the direction is undefined.
    /// </summary>
    public Vector3d EvaluateNormalized(double u, double v)
    {
        if (Kind is PolarBoxKind.Point or PolarBoxKind.PointWithBasis)
            return _pole;
        if (!HasAngularBounds || double.IsNaN(u) || (Kind == PolarBoxKind.Region && double.IsNaN(v)))
            return default;

        var angles = AngleBounds.Evaluate(u, v);
        var cosineU = Math.Cos(angles.X);
        if (Kind == PolarBoxKind.Arc)
            return _pole.Scale(cosineU).Subtract(_secondAxis.Scale(Math.Sin(angles.X)));

        var cosineV = Math.Cos(angles.Y);
        if (cosineU <= EffectiveZero || cosineV <= EffectiveZero)
            return default;

        var vector = _pole.Scale(cosineU).Subtract(_secondAxis.Scale(Math.Sin(angles.X)))
            .Add(_firstAxis.Scale(Math.Sin(angles.Y) * cosineU / cosineV));
        return vector.TryUnitize(out var unit) ? unit : default;
    }

    /// <summary>
    /// Copies the point, arc endpoints, or four corners in normalized domain order
    /// (0,0), (1,0), (1,1), (0,1). Empty and unbounded enclosures supply zero directions.
    /// </summary>
    /// <returns>The number of directions written. Undefined corners are zero vectors.</returns>
    /// <exception cref="ArgumentException"><paramref name="destination"/> is shorter than <see cref="BoundaryDirectionCount"/>.</exception>
    public int CopyBoundaryDirections(Span<Vector3d> destination)
    {
        var count = BoundaryDirectionCount;
        if (destination.Length < count)
            throw new ArgumentException("The destination is too short for the boundary directions.", nameof(destination));

        if (count > 0)
            destination[0] = EvaluateNormalized(0, 0);
        if (count == 2)
            destination[1] = EvaluateNormalized(1, 1);
        if (count == 4)
        {
            destination[1] = EvaluateNormalized(1, 0);
            destination[2] = EvaluateNormalized(1, 1);
            destination[3] = EvaluateNormalized(0, 1);
        }

        return count;
    }

    /// <summary>
    /// Moves the ends of each active angular interval outward by a signed amount.
    /// When an interval reaches the angle seam at ±π the enclosure becomes unbounded.
    /// </summary>
    /// <remarks>A negative amount contracts the intervals. An arc keeps its previous interval if
    /// the contraction reverses its ends. A region retains the adjusted ends.</remarks>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="radians"/> is nonfinite.</exception>
    public PolarBox3d Expand(double radians)
    {
        if (!double.IsFinite(radians))
            throw new ArgumentOutOfRangeException(nameof(radians));
        if (Kind is not (PolarBoxKind.Arc or PolarBoxKind.Region))
            return this;

        var expanded = Kind == PolarBoxKind.Arc ? AngleBounds.WithU(AngleBounds.U.Expand(radians)) : AngleBounds.Expand(radians);
        if (Kind == PolarBoxKind.Arc && expanded.Width < 0)
            return this;
        const double seam = Math.PI - EffectiveZero;
        var touchesSeam = expanded.Min.X <= -seam || expanded.Max.X >= seam ||
            Kind == PolarBoxKind.Region && (expanded.Min.Y <= -seam || expanded.Max.Y >= seam);
        var kind = touchesSeam ? PolarBoxKind.Unbounded : Kind;
        return WithKind(kind, expanded);
    }

    /// <summary>
    /// Checks angular reconstruction followed by reprojection on the native five-by-five sample grid.
    /// Empty and unbounded enclosures pass without sampling.
    /// </summary>
    public bool HasConsistentProjection()
    {
        if (Kind is not (PolarBoxKind.Arc or PolarBoxKind.Region))
            return true;

        for (var i = 0; i < 5; i++)
        for (var j = 0; j < 5; j++)
        {
            var u = i / 4.0;
            var v = j / 4.0;
            var angles = AngleBounds.Evaluate(u, v);
            if (angles.X > Math.PI / 2 - AngularTolerance || angles.Y > Math.PI / 2 - AngularTolerance)
                continue;

            var roundTrip = Project(EvaluateNormalized(u, v));
            if (Math.Abs(roundTrip.X - angles.X) > 1000 * AngularTolerance
                || (Kind == PolarBoxKind.Region && Math.Abs(roundTrip.Y - angles.Y) > 1000 * AngularTolerance))
                return false;
        }

        return true;
    }

    private static PolarBox3d Seed(Vector3d direction, Vector3d? secondAxis)
    {
        var origin = new Bounds2d(default(Point2d));
        if (secondAxis is { } axis)
        {
            var lengthSquared = axis.LengthSquared;
            if (!double.IsFinite(lengthSquared) || Math.Abs(lengthSquared - 1) > EffectiveZero)
                throw new ArgumentException("The basis axis must be a unit vector.", nameof(secondAxis));

            var projected = axis.Cross(direction).Cross(axis);
            if (projected.LengthSquared > SquaredZero && projected.TryUnitize(out var projectedPole))
            {
                var box = new PolarBox3d(PolarBoxKind.PointWithBasis, origin, projectedPole, axis.Cross(projectedPole), axis);
                return box.Include(direction);
            }
        }

        Frame3d.TryCreateAxes(direction, null, out var pole, out var first, out var second);
        return new(PolarBoxKind.Point, origin, pole, first, second);
    }

    private PolarBox3d IncludeAngles(Point2d angles)
    {
        var domain = AngleBounds.Include(angles);
        if (Kind == PolarBoxKind.Region && domain.Width < ArcTolerance)
        {
            // SolidCore WR-9 remaps (u, v) to (v, -u) under this basis rotation.
            var rotated = new Bounds2d(domain.Min.Y, -domain.Max.X, domain.Max.Y, -domain.Min.X);
            return new(PolarBoxKind.Arc, rotated, _pole, _secondAxis, _firstAxis.Scale(-1));
        }

        var kind = Kind == PolarBoxKind.Region || Math.Abs(angles.Y) > ArcTolerance
            ? PolarBoxKind.Region
            : PolarBoxKind.Arc;
        return WithKind(kind, domain);
    }

    private PolarBox3d WithKind(PolarBoxKind kind, Bounds2d domain) => new(kind, domain, _pole, _firstAxis, _secondAxis);

    private Point2d Project(Vector3d direction) =>
        new(SignedAngle(direction, _firstAxis), SignedAngle(direction, _secondAxis));

    private double SignedAngle(Vector3d direction, Vector3d normal)
    {
        if (!normal.Cross(direction).Cross(normal).TryUnitize(out var unit))
            return 0;

        var dot = unit.Dot(_pole);
        var angle = dot > 1 - EffectiveZero ? 0 : dot < -1 + EffectiveZero ? Math.PI : Math.Acos(dot);
        return _pole.Cross(unit).Dot(normal) < 0 ? -angle : angle;
    }

}
