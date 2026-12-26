// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineCurve::DeformToEndPointTargets in USD BRep v1.0.2. See NOTICE.
// Tangent frames follow solidcore-kernel/src/nurbs/b_spline_curve_n_lib.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Returns an endpoint deformation that keeps the input parameter domain.</summary>
    /// <param name="start">Optional position and tangent direction at the lower bound.</param>
    /// <param name="end">Optional position and tangent direction at the upper bound.</param>
    /// <remarks>
    /// An omitted tangent keeps its existing direction. The operation may elevate the degree and refine
    /// the knot vector to accommodate the displacement. The input curve is immutable.
    /// A specified nonzero direction shorter than 1e-12 uses the native partial frame with its X axis
    /// along positive Z. An originally stationary endpoint retains zero speed while its higher
    /// derivatives follow the native partial-frame rotation. An explicitly zero target is invalid.
    /// </remarks>
    /// <exception cref="ArgumentException">A target contains a nonfinite position or an invalid tangent.</exception>
    /// <exception cref="InvalidOperationException">A specified tangent has a nonfinite original control edge.</exception>
    /// <exception cref="ArithmeticException">The edited curve exceeds double precision.</exception>
    public BSplineCurve DeformEndpoints(CurveEndpointTarget start = default, CurveEndpointTarget end = default)
    {
        ValidateEndpointTargets(start, end);
        if (!start.RequestsEdit && !end.RequestsEdit)
            return this;

        var curve = IsClamped ? this : Extract(new(DomainStart, DomainEnd));
        var degree = Math.Max(3, Degree | 1);
        curve = curve.ElevateDegree(degree);

        // Two interior knots in each end region give the two endpoint transforms independent support.
        var width = DomainEnd - DomainStart;
        var firstBreak = DomainStart + .15 * width;
        var lastBreak = DomainEnd - .15 * width;
        var near = Math.Min(.001 * (1 + width), .35 * width);
        var active = curve._knots.AsSpan(degree + 1, curve._controlPoints.Length - degree - 1);
        var firstCount = 0;
        while (firstCount < active.Length && active[firstCount] <= firstBreak + near)
            firstCount++;
        var lastCount = 0;
        while (lastCount < active.Length - firstCount && active[^(lastCount + 1)] >= lastBreak - near)
            lastCount++;
        var middleCount = active.Length - firstCount - lastCount;

        Span<double> insertions = stackalloc double[4];
        var firstAdded = SelectEndDeformationKnots(active[..firstCount], DomainStart + .075 * width, firstBreak,
            near, insertions);
        var lastAdded = SelectEndDeformationKnots(active[(active.Length - lastCount)..], lastBreak,
            DomainEnd - .075 * width, near, insertions[firstAdded..]);
        var added = firstAdded + lastAdded;
        foreach (var knot in insertions[..added])
        {
            if (!(knot > DomainStart && knot < DomainEnd))
                throw new ArithmeticException("The curve interval cannot represent the endpoint deformation knots.");
        }
        if (added != 0)
            curve = curve.InsertSortedKnots(insertions[..added], nameof(start));
        firstCount += firstAdded;

        var firstKnotCount = degree + 1 + firstCount;
        var middleKnots = curve._knots.AsSpan(firstKnotCount, middleCount);
        var displacementKnots = new double[curve._knots.Length - middleCount];
        curve._knots.AsSpan(0, firstKnotCount).CopyTo(displacementKnots);
        curve._knots.AsSpan(firstKnotCount + middleCount).CopyTo(displacementKnots.AsSpan(firstKnotCount));

        var controls = curve._controlPoints;
        var firstControls = firstCount + (degree + 1) / 2;
        var displacement = new Point3d[controls.Length - middleCount];
        DisplaceEnd(controls.AsSpan(0, firstControls), displacement.AsSpan(0, firstControls),
            controls[0], controls[1].OffsetFrom(controls[0]), start);
        DisplaceEnd(controls.AsSpan(firstControls + middleCount), displacement.AsSpan(firstControls),
            controls[^1], controls[^1].OffsetFrom(controls[^2]), end);
        var field = FromControlNet(degree, displacement, displacementKnots);
        if (middleCount != 0)
            field = field.InsertSortedKnots(middleKnots, nameof(start), allowFullMultiplicity: true);

        var result = new Point3d[controls.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = controls[i].Along(field._controlPoints[i].OffsetFrom(default), 1);
        result[0] = start.Position ?? controls[0];
        result[^1] = end.Position ?? controls[^1];
        if (Array.Exists(result, static point => !point.IsFinite))
            throw new ArithmeticException("An edited control point exceeds the finite coordinate range.");
        return FromControlNet(degree, result, curve._knots, curve._weights);
    }

    internal static void ValidateEndpointTargets(CurveEndpointTarget start, CurveEndpointTarget end)
    {
        if (!start.IsValid)
            throw new ArgumentException("A finite endpoint position and a finite nonzero tangent are required when specified.", nameof(start));
        if (!end.IsValid)
            throw new ArgumentException("A finite endpoint position and a finite nonzero tangent are required when specified.", nameof(end));
    }

    private static int SelectEndDeformationKnots(ReadOnlySpan<double> existing, double first, double second,
        double near, Span<double> insertions)
    {
        if (existing.Length >= 2)
            return 0;
        if (existing.IsEmpty)
        {
            insertions[0] = first;
            insertions[1] = second;
            return 2;
        }

        var firstDistance = Math.Abs(existing[0] - first);
        var secondDistance = Math.Abs(existing[0] - second);
        insertions[0] = firstDistance <= near || (secondDistance > near && secondDistance > firstDistance) ? second : first;
        return 1;
    }

    private static void DisplaceEnd(ReadOnlySpan<Point3d> controls, Span<Point3d> displacements,
        Point3d endpoint, Vector3d chord, CurveEndpointTarget target)
    {
        var translation = (target.Position ?? endpoint).OffsetFrom(endpoint);
        if (target.TangentDirection is not { } direction)
        {
            if (!translation.IsFinite)
                throw new ArithmeticException("The endpoint displacement exceeds the finite coordinate range.");
            displacements.Fill(translation.AsPoint());
            return;
        }
        if (!chord.IsFinite)
            throw new InvalidOperationException("The original endpoint control edge is not finite.");

        // A clamped rational spline's endpoint jet is parallel to its Cartesian control edge.
        // Choose each frame's plane with the other tangent at unit length, and
        // turn the first frame's Y axis by the same angle as its X axis.
        var (fromX, fromY, fromBuilt) = BuildEndpointFrame(chord, EndpointFrameReference(direction));
        var (toX, toY, toBuilt) = BuildEndpointFrame(direction, EndpointFrameReference(chord));
        if (fromBuilt && toBuilt)
            toY = fromY.Scale(fromX.Dot(toX)).Subtract(fromX.Scale(fromY.Dot(toX)));
        else
            toY = toY.Scale(-1);

        // The native placement canonicalizes its axes and obtains Z from X cross Y.
        if (Math.Abs(toY.LengthSquared - 1) > 1e-14)
            _ = TryNormalizeEndpointFrameAxis(toY, out toY);
        if (Math.Abs(toX.Dot(toY)) > 1e-12)
        {
            (toX, toY, _) = BuildEndpointFrame(toX, toY);
        }
        _ = TryNormalizeEndpointFrameAxis(fromX.Cross(fromY), out var fromZ);
        _ = TryNormalizeEndpointFrameAxis(toX.Cross(toY), out var toZ);
        for (var i = 0; i < controls.Length; i++)
        {
            var offset = controls[i].OffsetFrom(endpoint);
            var delta = translation.Add(toX.Subtract(fromX).Scale(offset.Dot(fromX)))
                .Add(toY.Subtract(fromY).Scale(offset.Dot(fromY)))
                .Add(toZ.Subtract(fromZ).Scale(offset.Dot(fromZ)));
            if (!delta.IsFinite)
                throw new ArithmeticException("A control point displacement exceeds the finite coordinate range.");
            displacements[i] = delta.AsPoint();
        }
    }

    private const double EndpointFrameZeroSquared = 1e-24;

    private static Vector3d EndpointFrameReference(Vector3d value)
    {
        var length = Math.Sqrt(value.LengthSquared);
        if (double.IsPositiveInfinity(length) && value.TryNormalizeDirection(out var unit))
            return unit;
        return length > 0 ? value.Scale(1 / length) : value;
    }

    private static bool TryNormalizeEndpointFrameAxis(Vector3d value, out Vector3d axis)
    {
        var squaredLength = value.LengthSquared;
        if (squaredLength >= EndpointFrameZeroSquared)
        {
            if (double.IsFinite(squaredLength))
            {
                axis = squaredLength == 1 ? value : value.Divide(Math.Sqrt(squaredLength));
                return true;
            }
            if (value.TryNormalizeDirection(out axis))
                return true;
        }

        // The native routine writes Z on a failed unitization and retains the other axes.
        axis = new(0, 0, 1);
        return false;
    }

    private static (Vector3d X, Vector3d Y, bool Built) BuildEndpointFrame(Vector3d tangent, Vector3d reference)
    {
        var y = new Vector3d(0, 1, 0);
        if (!TryNormalizeEndpointFrameAxis(tangent, out var x))
            return (x, y, false);

        var z = x.Cross(reference);
        if (!(z.LengthSquared > EndpointFrameZeroSquared))
        {
            z = x.Cross(y);
            if (z.LengthSquared < EndpointFrameZeroSquared)
                z = x.Cross(new(0, 0, 1));
        }
        if (!TryNormalizeEndpointFrameAxis(z, out z))
            return (x, y, false);
        _ = TryNormalizeEndpointFrameAxis(z.Cross(x), out y);
        return (x, y, true);
    }
}
