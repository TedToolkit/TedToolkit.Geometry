// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts oriented and compound box mapping in SolidCore's surface/volume/p2.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>Contains two enclosing boxes of the image of a volume parameter region.</summary>
/// <param name="AxisAligned">The model-space axis-aligned enclosure.</param>
/// <param name="Oriented">The model-space enclosure aligned to the map or to its output sector.</param>
public readonly record struct VolumeImageBounds(Bounds3d AxisAligned, PseudoBox3d Oriented);

public abstract partial class VolumeMap3d
{
    /// <summary>Encloses the image of a local parameter box in model space.</summary>
    /// <param name="parameterBox">The ordered parameter intervals. Encoded unbounded ends are supported.</param>
    /// <returns>Axis-aligned and oriented enclosures. A composition propagates the enclosure through each map.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The box is invalid.</exception>
    /// <exception cref="ArithmeticException">The image of a bounded box exceeds the finite range.</exception>
    public VolumeImageBounds GetImageBounds(Bounds3d parameterBox)
        => EvaluateImageBounds(ReadParameterBox(parameterBox));

    private protected static VolumeIntervalBox ReadParameterBox(Bounds3d parameterBox)
    {
        if (parameterBox.IsInitial || parameterBox.HasNegativeVolume ||
            !parameterBox.Min.IsFinite || !parameterBox.Max.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(parameterBox));
        return VolumeIntervalBox.Decode(parameterBox);
    }

    private protected abstract VolumeImageBounds EvaluateImageBounds(VolumeIntervalBox parameters);

    private protected VolumeImageBounds PlaceImageBounds(
        VolumeIntervalBox parameters, VolumeIntervalBox aligned, VolumeIntervalBox oriented, Frame3d projectionBasis)
    {
        var world = aligned.ChangeCoordinates(Frame.XAxis, Frame.YAxis, Frame.ZAxis, Frame.Origin);
        var projectedU = Frame.ToWorld(projectionBasis.XAxis);
        var projectedV = Frame.ToWorld(projectionBasis.YAxis);
        var projectedW = Frame.ToWorld(projectionBasis.ZAxis);
        if (!PseudoBox3d.TryCreate(projectedU, projectedV, projectedW, Bounds3d.Empty, out var pseudoBox))
            throw new ArithmeticException("The projected volume basis is singular.");
        var (u, v, w) = pseudoBox.Basis;
        var i = new RoundedVector3d(u);
        var j = new RoundedVector3d(v);
        var k = new RoundedVector3d(w);
        var inverseU = j.Cross(k);
        var inverseV = k.Cross(i);
        var inverseW = i.Cross(j);
        var det = i.Dot(inverseU);
        var placed = oriented.ChangeCoordinates(ToBasis(projectedU), ToBasis(projectedV),
            ToBasis(projectedW), ToBasis(Frame.Origin.OffsetFrom(default)));
        if (parameters.IsFinite && (!world.IsFinite || !placed.IsFinite))
            throw new ArithmeticException("The image bounds exceed the finite range.");
        return new(world.Encode(), pseudoBox.WithIntervals(placed.Encode()));

        RoundedVector3d ToBasis(Vector3d vector)
        {
            if (vector == u)
                return new(1, 0, 0);
            if (vector == v)
                return new(0, 1, 0);
            if (vector == w)
                return new(0, 0, 1);
            var value = new RoundedVector3d(vector);
            return new(value.Dot(inverseU) / det, value.Dot(inverseV) / det, value.Dot(inverseW) / det);
        }
    }
}

internal readonly record struct VolumeIntervalBox(Interval X, Interval Y, Interval Z)
{
    internal bool IsFinite => X.IsFinite && Y.IsFinite && Z.IsFinite;

    internal static Interval Unbounded => new(double.NegativeInfinity, double.PositiveInfinity);

    internal static VolumeIntervalBox Decode(Bounds3d box) => new(Decode(box.X), Decode(box.Y), Decode(box.Z));

    internal Bounds3d Encode() => new(Encode(X), Encode(Y), Encode(Z));

    internal static Interval Decode(ParameterInterval axis)
    {
        var kind = axis.BoundaryKind;
        var low = kind is IntervalBoundaryKind.Unbounded or IntervalBoundaryKind.UnboundedMinimum
            ? double.NegativeInfinity : axis.Min;
        var high = kind is IntervalBoundaryKind.Unbounded or IntervalBoundaryKind.UnboundedMaximum
            ? double.PositiveInfinity : axis.Max;
        return new(low, high);
    }

    internal static ParameterInterval Encode(Interval axis)
    {
        var unbounded = ParameterInterval.Unbounded;
        var low = double.IsNegativeInfinity(axis.Low) ? unbounded.Min : axis.Low;
        var high = double.IsPositiveInfinity(axis.High) ? unbounded.Max : axis.High;
        return low <= high ? ParameterInterval.FromEndpoints(low, high) : unbounded;
    }

    internal VolumeIntervalBox ChangeCoordinates(Vector3d x, Vector3d y, Vector3d z, Point3d translation) =>
        ChangeCoordinates(new RoundedVector3d(x), new RoundedVector3d(y), new RoundedVector3d(z), new RoundedVector3d(translation));

    internal VolumeIntervalBox ChangeCoordinates(RoundedVector3d x, RoundedVector3d y, RoundedVector3d z,
        RoundedVector3d translation) =>
        new(Project(x.X, y.X, z.X) + translation.X, Project(x.Y, y.Y, z.Y) + translation.Y,
            Project(x.Z, y.Z, z.Z) + translation.Z);

    private Interval Project(Interval x, Interval y, Interval z) =>
        Multiply(X, x) + Multiply(Y, y) + Multiply(Z, z);

    internal static Interval Multiply(Interval a, Interval b)
    {
        if (a == default || b == default)
            return default;
        if (a == (Interval)1)
            return b;
        if (b == (Interval)1)
            return a;
        if (a == (Interval)(-1))
            return new(-b.High, -b.Low);
        if (b == (Interval)(-1))
            return new(-a.High, -a.Low);
        var ll = Product(a.Low, b.Low);
        var lh = Product(a.Low, b.High);
        var hl = Product(a.High, b.Low);
        var hh = Product(a.High, b.High);
        return Interval.Outward(Math.Min(Math.Min(ll, lh), Math.Min(hl, hh)), Math.Max(Math.Max(ll, lh), Math.Max(hl, hh)));

        static double Product(double first, double second) => first == 0 || second == 0 ? 0 : first * second;
    }

    internal static (Interval Cosine, Interval Sine) ReadTrigonometricRanges(Interval angles)
    {
        if (angles == default)
            return (1, 0);
        if (!angles.IsFinite || angles.High - angles.Low >= Math.Tau ||
            angles.Magnitude > 1e12)
            return (new(-1, 1), new(-1, 1));

        var (sa, ca) = Math.SinCos(angles.Low);
        var (sb, cb) = Math.SinCos(angles.High);
        var start = Math.Atan2(sa, ca);
        var width = angles.High - angles.Low;
        // Extend the critical-angle test across argument reduction and affine-angle roundoff.
        var slack = 8 * (Math.BitIncrement(1d) - 1) * (1 + angles.Magnitude);
        var cosine = Range(ca, cb, 0, Math.PI);
        var sine = Range(sa, sb, Math.PI / 2, -Math.PI / 2);
        return (cosine, sine);

        Interval Range(double a, double b, double positive, double negative) =>
            new(Contains(negative) ? -1 : Math.Max(-1, Math.BitDecrement(Math.Min(a, b))),
                Contains(positive) ? 1 : Math.Min(1, Math.BitIncrement(Math.Max(a, b))));

        bool Contains(double phase)
        {
            var distance = phase - start;
            if (distance < 0)
                distance += Math.Tau;
            return distance <= width + slack || distance >= Math.Tau - slack;
        }
    }
}
