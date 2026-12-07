// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmPseudoBox.cpp and SmExtent3d::Circumscribe, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct PseudoBox3d
{
    /// <summary>Evaluates three normalized parameters on the basis intervals.</summary>
    public Point3d Evaluate(double first, double second, double third) =>
        EvaluateAbsolute(Intervals.Evaluate(first, second, third));

    /// <summary>Combines the supplied absolute basis coordinates into a world position.</summary>
    public Point3d EvaluateAbsolute(Point3d coordinates) =>
        First.Scale(coordinates.X).Add(Second.Scale(coordinates.Y)).Add(Third.Scale(coordinates.Z)).AsPoint();

    /// <summary>Finds the absolute basis coordinates of the world point.</summary>
    /// <returns>False for undefined intervals, a singular basis, or nonfinite coordinates.</returns>
    public bool TryInvertAbsolute(Point3d world, out Point3d coordinates)
    {
        coordinates = default;
        if (!IsDefined || !world.IsFinite)
            return false;

        var first = First;
        var second = Second;
        var third = Third;
        var determinant = Determinant(first, second, third);
        if (Math.Abs(determinant) <= EffectiveZero || !double.IsFinite(determinant))
            return false;

        var vector = world.OffsetFrom(default);
        coordinates = new(Determinant(vector, second, third) / determinant,
            Determinant(first, vector, third) / determinant, Determinant(first, second, vector) / determinant);
        if (coordinates.IsFinite)
            return true;
        coordinates = default;

        // The products in a determinant can overflow before their sum cancels.
        var point = ScaledVector3d.From(vector);
        var a = ScaledVector3d.From(first);
        var b = ScaledVector3d.From(second);
        var c = ScaledVector3d.From(third);
        var bc = b.Cross(c);
        var volume = a.Dot(bc);
        if (volume.IsZero)
            return false;
        var projected = new Point3d(point.Dot(bc).Divide(volume).ToDouble(), point.Dot(c.Cross(a)).Divide(volume).ToDouble(),
            point.Dot(a.Cross(b)).Divide(volume).ToDouble());
        if (!projected.IsFinite)
            return false;
        coordinates = projected;
        return true;
    }

    /// <summary>Inverts the normalized mapping and checks the resulting coordinates against the unit intervals.</summary>
    /// <remarks>Extrapolated coordinates can accompany a false result.</remarks>
    public bool TryInvert(Point3d world, out Point3d parameters)
    {
        parameters = default;
        if (!TryInvertAbsolute(world, out var coordinates))
            return false;

        var valid = TryNormalizeCoordinates(coordinates, out parameters);
        return valid && InUnitInterval(parameters.X) && InUnitInterval(parameters.Y) && InUnitInterval(parameters.Z);
    }

    /// <summary>Converts absolute basis coordinates to normalized parameters, allowing extrapolation.</summary>
    /// <remarks>An off-axis coordinate on a collapsed interval produces minus one and a false result.</remarks>
    public bool TryNormalizeCoordinates(Point3d absolute, out Point3d parameters)
    {
        parameters = default;
        if (!IsDefined)
            return false;

        var x = NormalizeCoordinate(GetInterval(0), absolute.X, out var hasX);
        var y = NormalizeCoordinate(GetInterval(1), absolute.Y, out var hasY);
        var z = NormalizeCoordinate(GetInterval(2), absolute.Z, out var hasZ);
        parameters = new(x, y, z);
        return hasX && hasY && hasZ;
    }

    /// <summary>Checks whether the world point's basis coordinates lie within the intervals.</summary>
    public bool Contains(Point3d point, double tolerance = 0) =>
        TryInvertAbsolute(point, out var coordinates) && Intervals.Contains(coordinates, tolerance);

    /// <summary>Classifies a world point independently against each basis interval.</summary>
    /// <remarks>A singular or undefined box produces three unknown classifications.</remarks>
    public (IntervalPointLocation First, IntervalPointLocation Second, IntervalPointLocation Third) Classify(
        Point3d point, double tolerance = EffectiveZero) =>
        TryInvertAbsolute(point, out var coordinates) ? Intervals.Classify(coordinates, tolerance)
            : (IntervalPointLocation.Unknown, IntervalPointLocation.Unknown, IntervalPointLocation.Unknown);

    /// <summary>Checks whether the other box contains every corner of this box within the basis-coordinate tolerance.</summary>
    public bool IsContainedBy(PseudoBox3d other, double tolerance = 0)
    {
        Span<Point3d> corners = stackalloc Point3d[8];
        CopyCorners(corners);
        foreach (var corner in corners)
        {
            if (!other.Contains(corner, tolerance))
                return false;
        }
        return true;
    }

    /// <summary>Uses the requested basis to enclose the corners of both boxes.</summary>
    public bool TryUnion(PseudoBox3d other, Vector3d first, Vector3d second, Vector3d third, out PseudoBox3d box)
    {
        if (!Empty.TryWithBasis(first, second, third, out box))
            return false;

        Span<Point3d> corners = stackalloc Point3d[16];
        CopyCorners(corners[..8]);
        other.CopyCorners(corners[8..]);
        foreach (var corner in corners)
        {
            if (!box.TryInvertAbsolute(corner, out var coordinates))
            {
                box = Empty;
                return false;
            }
            box = box.WithIntervals(box.Intervals.Include(coordinates));
        }
        return true;
    }

    /// <summary>Returns the axis-aligned extent computed by SMLib's circumscription rules.</summary>
    /// <remarks>
    /// A signed axis alignment uses the native interval permutation. A bounded skew box
    /// contributes its corners, and an oblique unbounded box yields fully unbounded extents.
    /// </remarks>
    public Bounds3d GetAxisAlignedBounds()
    {
        if (TryGetWorldAxisAlignment(out var axes))
            return Intervals.RemapSignedAxes(axes);
        if (!IsBounded)
            return Bounds3d.Unbounded;

        Span<Point3d> corners = stackalloc Point3d[8];
        CopyCorners(corners);
        var extent = new Bounds3d(corners[0]);
        foreach (var corner in corners[1..])
            extent = extent.Include(corner);
        return extent;
    }

    /// <summary>Gets the native corner sequence around the lower face and then the upper face.</summary>
    public IReadOnlyList<Point3d> GetCorners()
    {
        var corners = new Point3d[8];
        CopyCorners(corners);
        return corners;
    }

    /// <summary>Gets the twelve directed pairs of world endpoints in SMLib edge order.</summary>
    public IReadOnlyList<(Point3d Start, Point3d End)> GetEdges()
    {
        var corners = new Point3d[8];
        for (var i = 0; i < corners.Length; i++)
            corners[i] = Evaluate((i >> 1) & 1, i & 1, i >> 2);
        return Bounds3d.ConnectOrderedCorners(corners);
    }

    /// <summary>Gets the two supporting planes for each basis axis, with outward unit normals.</summary>
    public IReadOnlyList<(Point3d Origin, Vector3d OutwardNormal)> GetFacePlanes()
    {
        var planes = new (Point3d Origin, Vector3d OutwardNormal)[6];
        CopyFacePlanes(planes);
        return planes;
    }

    /// <summary>Tests the half-lengths and returns the center and largest deviation.</summary>
    public bool IsPointSized(double tolerance, out Point3d center, out double deviation)
    {
        center = Evaluate(0.5, 0.5, 0.5);
        deviation = MaximumLength / 2;
        return deviation < ScaledTolerance(tolerance);
    }

    /// <summary>Tests deviations from a line through the center parallel to the first basis axis.</summary>
    public bool IsLinear(double tolerance, out Point3d center, out Vector3d tangent, out double deviation)
    {
        center = Evaluate(0.5, 0.5, 0.5);
        tangent = First;
        deviation = Math.Max(Size.Y, Size.Z) / 2;
        return deviation < ScaledTolerance(tolerance);
    }

    /// <summary>Tests whether any half-length is below tolerance and returns a reference plane through the center.</summary>
    /// <remarks>The normal is the cyclic cross product across the last flat basis interval.
    /// If there is no flat interval, the normal is the cross product of the first two basis vectors.</remarks>
    public bool IsPlanar(out Point3d center, out Vector3d normal, out double deviation, double tolerance = EffectiveZero)
    {
        // SolidCore geom/pseudo_box.rs::is_planar selects the last flat interval (WR-790).
        center = Evaluate(0.5, 0.5, 0.5);
        var size = Size;
        deviation = Math.Min(size.X, Math.Min(size.Y, size.Z)) / 2;
        var threshold = ScaledTolerance(tolerance);
        normal = size.Z / 2 < threshold ? First.Cross(Second) :
            size.Y / 2 < threshold ? Third.Cross(First) :
            size.X / 2 < threshold ? Second.Cross(Third) : First.Cross(Second);
        return deviation < threshold;
    }

    /// <summary>Replaces unbounded intervals with finite intervals in the same basis.</summary>
    public PseudoBox3d ApproximateUnbounded(Point3d center = default, double halfSize = 33) =>
        ApproximateUnbounded(out _, center, halfSize);

    /// <summary>Also returns the padded intervals, expressed in the box's basis coordinates.</summary>
    public PseudoBox3d ApproximateUnbounded(out Bounds3d paddedIntervals, Point3d center = default, double halfSize = 33)
    {
        var x = GetInterval(0).ApproximateUnbounded(out var paddedX, center.X, halfSize).Ordered();
        var y = GetInterval(1).ApproximateUnbounded(out var paddedY, center.Y, halfSize).Ordered();
        var z = GetInterval(2).ApproximateUnbounded(out var paddedZ, center.Z, halfSize).Ordered();
        paddedIntervals = new(paddedX, paddedY, paddedZ);
        return WithIntervals(new(x, y, z));
    }

    private void CopyCorners(Span<Point3d> corners)
    {
        var origin = EvaluateAbsolute(Intervals.Min);
        var size = Size;
        var first = First.Scale(size.X);
        var second = Second.Scale(size.Y);
        var third = Third.Scale(size.Z);
        corners[0] = origin;
        corners[1] = origin.Along(first, 1);
        corners[2] = corners[1].Along(second, 1);
        corners[3] = origin.Along(second, 1);
        for (var i = 0; i < 4; i++)
            corners[i + 4] = corners[i].Along(third, 1);
    }

    private void CopyFacePlanes(Span<(Point3d Origin, Vector3d OutwardNormal)> faces)
    {
        var origin = EvaluateAbsolute(Intervals.Min);
        var size = Size;
        var first = First.Scale(size.X);
        var second = Second.Scale(size.Y);
        var third = Third.Scale(size.Z);
        var sign = Determinant(First, Second, Third) > 0 ? -1 : 1;
        SetFacePair(faces[..2], origin.Along(second.Add(third), 0.5), first, Second.Cross(Third), sign);
        SetFacePair(faces[2..4], origin.Along(third.Add(first), 0.5), second, Third.Cross(First), sign);
        SetFacePair(faces[4..6], origin.Along(first.Add(second), 0.5), third, First.Cross(Second), sign);
    }

    private double ScaledTolerance(double tolerance) =>
        tolerance == EffectiveZero ? EffectiveZero * (1 + MaximumLength) : tolerance;

    private static void SetFacePair(Span<(Point3d, Vector3d)> faces, Point3d low, Vector3d offset, Vector3d normal, int sign)
    {
        normal.TryUnitize(out var unitNormal);
        faces[0] = (low, unitNormal.Scale(sign));
        faces[1] = (low.Along(offset, 1), unitNormal.Scale(-sign));
    }

    private static bool InUnitInterval(double value) => !(value < -EffectiveZero || value > 1 + EffectiveZero);

    private static double NormalizeCoordinate(ParameterInterval interval, double value, out bool available)
    {
        if (interval.Length > EffectiveZero)
        {
            available = true;
            var numerator = value - interval.Min;
            return interval.Length < Math.Abs(numerator) * EffectiveZero ? Undefined : numerator / interval.Length;
        }

        available = interval.Contains(value, EffectiveZero);
        return available ? 0 : -1;
    }
}
