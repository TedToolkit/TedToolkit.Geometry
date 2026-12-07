// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmPseudoBox.cpp and the plane intersection routines in SmGeomUtility.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct PseudoBox3d
{
    /// <summary>Measures distance to the face, edge, or vertex selected by the native outside-plane test.</summary>
    /// <remarks>An invalid extent with more than three outside planes yields the native failure value, 1001.</remarks>
    public double DistanceTo(Point3d point)
    {
        Span<(Point3d Origin, Vector3d OutwardNormal)> faces = stackalloc (Point3d, Vector3d)[6];
        CopyFacePlanes(faces);
        Span<(Point3d Origin, Vector3d OutwardNormal)> exterior = stackalloc (Point3d, Vector3d)[3];
        var count = 0;
        var distance = 0.0;
        var vector = point.OffsetFrom(default);
        foreach (var face in faces)
        {
            var signedDistance = SignedSide(face, vector);
            if (!(signedDistance > EffectiveZero))
                continue;
            if (count == exterior.Length)
                return 1001;

            distance = signedDistance;
            exterior[count++] = face;
        }

        if (count < 2)
            return distance;

        var a = new Plane3d(exterior[0].Origin, exterior[0].OutwardNormal);
        var b = new Plane3d(exterior[1].Origin, exterior[1].OutwardNormal);
        var undefinedPoint = new Point3d(Undefined, Undefined, Undefined);
        if (count == 3)
        {
            var c = new Plane3d(exterior[2].Origin, exterior[2].OutwardNormal);
            var vertex = a.TryIntersect(b, c, out var intersection) ? intersection : undefinedPoint;
            return Math.Sqrt(point.OffsetFrom(vertex).LengthSquared);
        }

        return a.TryIntersect(b, out var line, out _)
            ? line.ClosestPointTo(point).Distance
            : Math.Sqrt(point.OffsetFrom(undefinedPoint).LengthSquared);
    }

    /// <summary>Returns the unsigned plane distance using the pinned corner scan.</summary>
    /// <remarks>The native scan's tolerance and order are retained, including for planes cutting the box.</remarks>
    public double DistanceToPlane(Point3d origin, Vector3d normal)
    {
        Span<Point3d> corners = stackalloc Point3d[8];
        CopyCorners(corners);
        var distance = LargeParameter;
        var offset = -normal.Dot(origin.OffsetFrom(default));
        var sawNegativeSide = false;
        foreach (var corner in corners)
        {
            var signedDistance = normal.Dot(corner.OffsetFrom(default)) + offset;
            if (signedDistance < EffectiveZero)
            {
                sawNegativeSide = true;
            }
            else if (signedDistance > EffectiveZero)
            {
                if (sawNegativeSide)
                    return 0;
            }
            else
            {
                return 0;
            }

            var magnitude = Math.Abs(signedDistance);
            if (magnitude < distance)
                distance = magnitude;
        }
        return distance;
    }

    /// <summary>Tests separation using the six face planes of each box.</summary>
    /// <remarks>The test uses only face planes, matching SMLib's geometric predicate.</remarks>
    public bool IsDisjointFrom(PseudoBox3d other) => SeparatesByFace(other) || other.SeparatesByFace(this);

    /// <summary>Finds the infinite line's crossing count and parameters using the box's supporting planes.</summary>
    /// <remarks>
    /// False indicates a reversed interval or a direction shorter than the numeric
    /// tolerance. A valid query can return zero, one, or two crossings.
    /// </remarks>
    public bool TryGetLineCrossings(Point3d origin, Vector3d direction, out int count, out ParameterInterval parameters)
    {
        count = 0;
        parameters = ParameterInterval.Empty;
        if (HasNegativeVolume || direction.LengthSquared < EffectiveZero * EffectiveZero)
            return false;

        var minToLine = EvaluateAbsolute(Intervals.Min).OffsetFrom(origin);
        var maxToLine = EvaluateAbsolute(Intervals.Max).OffsetFrom(origin);
        var first = PlaneSlab(Second.Cross(Third), minToLine, maxToLine, direction);
        var second = PlaneSlab(Third.Cross(First), minToLine, maxToLine, direction);
        var third = PlaneSlab(First.Cross(Second), minToLine, maxToLine, direction);
        var min = Math.Max(third.Min, Math.Max(first.Min, second.Min));
        var max = Math.Min(third.Max, Math.Min(first.Max, second.Max));
        var midpointParameter = (min + max) / 2;
        var midpoint = origin.Along(direction, midpointParameter);
        if (!Contains(midpoint, EffectiveZero * (1 + midpoint.MaximumMagnitude)))
            return true;

        if (Math.Abs(min - max) < EffectiveZero)
        {
            count = 1;
            parameters = new(midpointParameter);
        }
        else if (min < max)
        {
            count = 2;
            parameters = new(min, max);
        }
        return true;
    }

    /// <summary>Gets the parameter interval of a line through the point along a positive world axis.</summary>
    /// <param name="origin">The starting point for line parameters.</param>
    /// <param name="worldAxis">Zero for X, one for Y, and two for Z.</param>
    /// <exception cref="ArgumentOutOfRangeException">The axis index is outside zero through two.</exception>
    public ParameterInterval GetWorldAxisLineInterval(Point3d origin, int worldAxis)
    {
        var direction = worldAxis switch
        {
            0 => UnitX,
            1 => UnitY,
            2 => UnitZ,
            _ => throw new ArgumentOutOfRangeException(nameof(worldAxis)),
        };
        TryGetLineCrossings(origin, direction, out _, out var parameters);
        return parameters;
    }

    private bool SeparatesByFace(PseudoBox3d other)
    {
        Span<(Point3d Origin, Vector3d OutwardNormal)> faces = stackalloc (Point3d, Vector3d)[6];
        Span<Point3d> corners = stackalloc Point3d[8];
        CopyFacePlanes(faces);
        other.CopyCorners(corners);
        foreach (var face in faces)
        {
            var allOutside = true;
            foreach (var corner in corners)
            {
                if (SignedSide(face, corner.OffsetFrom(default)) < EffectiveZero)
                {
                    allOutside = false;
                    break;
                }
            }
            if (allOutside)
                return true;
        }
        return false;
    }

    private static double SignedSide((Point3d Origin, Vector3d OutwardNormal) face, Vector3d point) =>
        face.OutwardNormal.Dot(point) - face.Origin.OffsetFrom(default).Dot(face.OutwardNormal);

    private static (double Min, double Max) PlaneSlab(
        Vector3d planeNormal, Vector3d minimumOffset, Vector3d maximumOffset, Vector3d direction)
    {
        var denominator = planeNormal.Dot(direction);
        if (!(Math.Abs(denominator) > EffectiveZero))
            return (-LargeParameter, LargeParameter);
        var a = minimumOffset.Dot(planeNormal) / denominator;
        var b = maximumOffset.Dot(planeNormal) / denominator;
        return denominator > 0 ? (a, b) : (b, a);
    }
}
