// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineCurve::CreatePlaneProjection and N_CrvProjectOntoPlane in USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    /// <summary>Projects the spline onto a plane along parallel lines or from a perspective eye.</summary>
    /// <param name="projection">The target plane and projection direction or eye.</param>
    /// <param name="projected">The projected homogeneous spline with the same degree and knots, or null on failure.</param>
    /// <returns>Whether a finite control net with at least one nonzero weight could be constructed.</returns>
    /// <remarks>
    /// A parallel direction must cross the plane. A perspective eye must lie off the plane.
    /// Perspective changes the weights, so some curve parameters can have undefined Cartesian projections.
    /// All controls may be rescaled by a common power of two to remain representable.
    /// </remarks>
    public bool TryProjectOntoPlane(PlaneProjection3d projection, [NotNullWhen(true)] out HomogeneousBSplineCurve? projected) =>
        TryProjectControlNet(projection, Degree, _knots, _controls, [], [], out projected);

    internal static bool TryProjectControlNet(PlaneProjection3d projection, int degree, ReadOnlySpan<double> knots,
        ReadOnlySpan<HomogeneousPoint3d> homogeneous, ReadOnlySpan<Point3d> cartesian, ReadOnlySpan<double> weights,
        [NotNullWhen(true)] out HomogeneousBSplineCurve? projected, (Vector3d X, Vector3d Y)? perspectiveAxes = null)
    {
        projected = null;
        var perspective = projection.Kind == PlaneProjection3d.ProjectionKind.Perspective;
        Vector3d normal;
        Vector3d direction;
        ScaledNumber divisor;
        if (perspective)
        {
            direction = projection.Auxiliary;
            if (!TryGetPerspectivePlane(projection, out normal, out divisor))
                return false;
        }
        else
        {
            if (!projection.TryGetParallelDirections(out normal, out direction, out var cosine))
                return false;
            divisor = ScaledNumber.From(cosine);
        }

        var count = homogeneous.IsEmpty ? cartesian.Length : homogeneous.Length;
        var scaled = new ScaledControl[count];
        var smallestExponent = long.MaxValue;
        var largestExponent = long.MinValue;
        var hasNonzeroWeight = false;
        for (var i = 0; i < count; i++)
        {
            var control = homogeneous.IsEmpty
                ? ScaledControl.From(cartesian[i], weights.IsEmpty ? 1 : weights[i])
                : ScaledControl.From(homogeneous[i]);
            // The homogeneous map adds offset times the direction or eye to the numerator.
            // In perspective mode the new weight is the signed depth divided by the eye's depth from the plane.
            var weight = perspective ? PlaneOffset(control, direction.AsPoint(), normal).Divide(divisor) : control.Weight;
            if (perspectiveAxes is { } axes)
            {
                // Use coordinates relative to the eye's normal projection onto the plane.
                // The plane need not be positioned near the model's world origin.
                scaled[i] = new(PlaneOffset(control, direction.AsPoint(), axes.X.Scale(-1)),
                    PlaneOffset(control, direction.AsPoint(), axes.Y.Scale(-1)), default, weight);
            }
            else
            {
                var offset = PlaneOffset(control, projection.Origin, normal).Divide(divisor);
                scaled[i] = new(control.X.Add(offset.Multiply(ScaledNumber.From(direction.X))),
                    control.Y.Add(offset.Multiply(ScaledNumber.From(direction.Y))),
                    control.Z.Add(offset.Multiply(ScaledNumber.From(direction.Z))), weight);
            }
            scaled[i].IncludeExponents(ref smallestExponent, ref largestExponent);
            hasNonzeroWeight |= !weight.IsZero;
        }

        const int largestDoubleExponent = 1023;
        const int smallestDoubleExponent = -1074;
        var minimumShift = largestExponent - largestDoubleExponent;
        var maximumShift = smallestExponent - smallestDoubleExponent;
        if (!hasNonzeroWeight || minimumShift > maximumShift)
            return false;

        // If a common scale is needed, keep the smallest components normal when the range permits it.
        var shift = minimumShift <= 0 && maximumShift >= 0
            ? 0
            : Math.Max(minimumShift, Math.Min(0, smallestExponent + 1022));
        var controls = new HomogeneousPoint3d[count];
        for (var i = 0; i < count; i++)
            controls[i] = scaled[i].ToControl(shift);
        projected = new(degree, controls, knots);
        return true;
    }

    internal static bool TryGetPerspectiveNormal(PlaneProjection3d projection, out Vector3d normal) =>
        TryGetPerspectivePlane(projection, out normal, out _);

    private static bool TryGetPerspectivePlane(PlaneProjection3d projection, out Vector3d normal, out ScaledNumber divisor)
    {
        normal = default;
        divisor = default;
        if (projection.Kind != PlaneProjection3d.ProjectionKind.Perspective || !projection.Origin.IsFinite ||
            !projection.Auxiliary.IsFinite || !projection.Axis.TryNormalizeDirection(out normal))
            return false;
        divisor = PlaneOffset(ScaledControl.From(projection.Origin, 1), projection.Auxiliary.AsPoint(), normal);
        return !divisor.IsZero;
    }

    private static ScaledNumber PlaneOffset(ScaledControl control, Point3d origin, Vector3d normal)
    {
        return ProjectComponent(control.X, origin.X, normal.X)
            .Add(ProjectComponent(control.Y, origin.Y, normal.Y))
            .Add(ProjectComponent(control.Z, origin.Z, normal.Z));

        ScaledNumber ProjectComponent(ScaledNumber component, double coordinate, double direction) =>
            control.Weight.Multiply(ScaledNumber.From(coordinate)).Subtract(component).Multiply(ScaledNumber.From(direction));
    }

    private readonly record struct ScaledControl(ScaledNumber X, ScaledNumber Y, ScaledNumber Z, ScaledNumber Weight)
    {
        public static ScaledControl From(Point3d point, double weight)
        {
            var scaledWeight = ScaledNumber.From(weight);
            return new(ScaledNumber.From(point.X).Multiply(scaledWeight), ScaledNumber.From(point.Y).Multiply(scaledWeight),
                ScaledNumber.From(point.Z).Multiply(scaledWeight), scaledWeight);
        }

        public static ScaledControl From(HomogeneousPoint3d point) =>
            new(ScaledNumber.From(point.Numerator.X), ScaledNumber.From(point.Numerator.Y),
                ScaledNumber.From(point.Numerator.Z), ScaledNumber.From(point.Weight));

        public void IncludeExponents(ref long smallest, ref long largest)
        {
            Include(X, ref smallest, ref largest);
            Include(Y, ref smallest, ref largest);
            Include(Z, ref smallest, ref largest);
            Include(Weight, ref smallest, ref largest);

            static void Include(ScaledNumber value, ref long min, ref long max)
            {
                if (value.IsZero)
                    return;
                min = Math.Min(min, value.Exponent);
                max = Math.Max(max, value.Exponent);
            }
        }

        public HomogeneousPoint3d ToControl(long shift) =>
            new(new(Shift(X, shift), Shift(Y, shift), Shift(Z, shift)), Shift(Weight, shift));

        private static double Shift(ScaledNumber value, long shift) =>
            new ScaledNumber(value.Significand, value.Exponent - shift).ToDouble();
    }
}
