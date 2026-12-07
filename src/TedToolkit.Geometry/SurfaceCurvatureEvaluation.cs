// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts smsurf_EvaluateGeometric and smsurf_EvaluateNormalSection in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

internal readonly record struct SurfaceCurvatureEvaluation(
    Vector3d Normal, ScaledVector3d FirstForm, ScaledVector3d SecondForm,
    ScaledNumber GaussianCurvature, ScaledNumber MeanCurvature,
    ScaledNumber MaximumCurvature, ScaledNumber MinimumCurvature, Vector3d MaximumDirection, Vector3d MinimumDirection)
{
    public static bool TryCreate(
        ScaledVector3d du, ScaledVector3d dv, ScaledVector3d duu, ScaledVector3d duv, ScaledVector3d dvv,
        Vector3d? limitingNormal, out SurfaceCurvatureEvaluation result)
    {
        result = default;
        var cross = du.Cross(dv);
        if (cross.IsZero && (du.IsZero != dv.IsZero) && limitingNormal is { } limit && limit.TryNormalizeDirection(out var unitLimit))
        {
            var direction = ScaledVector3d.From(unitLimit);
            if (du.IsZero)
                du = dv.Cross(direction);
            else
                dv = direction.Cross(du);
            cross = du.Cross(dv);
        }

        if (cross.IsZero)
            return false;

        var area = cross.Length;
        var normal = cross.Unit(area);
        var scaledNormal = ScaledVector3d.From(normal);
        var e = du.Dot(du);
        var f = du.Dot(dv);
        var g = dv.Dot(dv);
        var l = duu.Dot(scaledNormal);
        var m = duv.Dot(scaledNormal);
        var n = dvv.Dot(scaledNormal);
        var lengthU = e.SquareRoot();
        var orthogonalLengthV = area.Divide(lengthU);

        // Express II in the orthonormal frame with first axis along U.
        // The triangular change of coordinates uses the cross product for
        // its second pivot, avoiding cancellation in E * G - F * F.
        var one = ScaledNumber.From(1);
        var shear = f.Divide(e);
        var twiceMixed = m.Multiply(ScaledNumber.From(2));
        var a = l.Divide(e);
        var b = ScaledNumber.DifferenceOfProducts(m, one, shear, l).Divide(area);
        var c = ScaledNumber.DifferenceOfProducts(n, one, shear,
            ScaledNumber.DifferenceOfProducts(twiceMixed, one, shear, l))
            .Divide(orthogonalLengthV.Multiply(orthogonalLengthV));
        var determinant = ScaledNumber.DifferenceOfProducts(l, n, m, m).Divide(area.Multiply(area));
        var half = ScaledNumber.From(.5);
        var mean = a.Add(c).Multiply(half);
        var halfDifference = a.Subtract(c).Multiply(half);
        var radius = halfDifference.Multiply(halfDifference).Add(b.Multiply(b)).SquareRoot();
        var (largest, smallest) = GetPrincipalCurvatures(mean, radius, determinant);

        var tangentU = du.Unit(lengthU);
        // Crossing unit vectors keeps the second tangent independent of the parameter speeds.
        if (!normal.Cross(tangentU).TryNormalizeDirection(out var tangentV))
            return false;

        var maximum = tangentU;
        if (!radius.IsZero)
        {
            // Set the larger eigenvector component to one and solve for the
            // other using the sum of magnitudes in the denominator.
            var alongU = halfDifference.Significand >= 0;
            var denominator = alongU ? radius.Add(halfDifference) : radius.Subtract(halfDifference);
            var ratio = b.Divide(denominator).ToDouble();
            maximum = alongU ? tangentU.Add(tangentV.Scale(ratio)) : tangentV.Add(tangentU.Scale(ratio));
        }

        if (!maximum.TryNormalizeDirection(out var maximumDirection) ||
            !normal.Cross(maximumDirection).TryNormalizeDirection(out var minimumDirection))
            return false;

        result = new(normal, new(e, f, g), new(l, m, n), determinant, mean, largest, smallest, maximumDirection, minimumDirection);
        return true;
    }

    public bool TryGetCurvature(out SurfaceCurvature3d result)
    {
        result = default;
        var first = FirstForm.ToVector();
        var second = SecondForm.ToVector();
        var gaussian = GaussianCurvature.ToDouble();
        var mean = MeanCurvature.ToDouble();
        var maximum = MaximumCurvature.ToDouble();
        var minimum = MinimumCurvature.ToDouble();
        if (!first.IsFinite || !second.IsFinite || !double.IsFinite(gaussian) ||
            !double.IsFinite(mean) || !double.IsFinite(maximum) || !double.IsFinite(minimum))
            return false;

        result = new(Normal, new(first.X, first.Y, first.Z), new(second.X, second.Y, second.Z),
            gaussian, mean, maximum, minimum, MaximumDirection, MinimumDirection);
        return true;
    }

    public bool TryGetNormalSection(Vector3d direction, out SurfaceNormalSection3d section)
    {
        section = default;
        if (!direction.IsFinite ||
            !TryEvaluateSection(ScaledVector3d.From(direction), out var cosine, out var sine, out var value))
            return false;

        var curvature = value.ToDouble();
        var projected = MaximumDirection.Scale(cosine.ToDouble()).Add(MinimumDirection.Scale(sine.ToDouble()));
        if (!double.IsFinite(curvature) || !projected.TryNormalizeDirection(out var tangent))
            return false;

        section = new(Normal, tangent, curvature);
        return true;
    }

    public bool TryMeasureNormalCurvature(ScaledVector3d direction, out ScaledNumber curvature) =>
        TryEvaluateSection(direction, out _, out _, out curvature);

    private bool TryEvaluateSection(
        ScaledVector3d input, out ScaledNumber cosine, out ScaledNumber sine, out ScaledNumber curvature)
    {
        var x = input.Dot(ScaledVector3d.From(MaximumDirection));
        var y = input.Dot(ScaledVector3d.From(MinimumDirection));
        var length = x.Multiply(x).Add(y.Multiply(y)).SquareRoot();
        cosine = sine = curvature = default;
        if (length.MagnitudeWithin(input.Length.Multiply(ScaledNumber.From(1e-12))))
            return false;

        cosine = x.Divide(length);
        sine = y.Divide(length);
        curvature = MaximumCurvature.Multiply(cosine.Multiply(cosine)).Add(MinimumCurvature.Multiply(sine.Multiply(sine)));
        return true;
    }

    private static (ScaledNumber Maximum, ScaledNumber Minimum) GetPrincipalCurvatures(
        ScaledNumber mean, ScaledNumber radius, ScaledNumber determinant)
    {
        var maximum = mean.Add(radius);
        var minimum = mean.Subtract(radius);
        var half = ScaledNumber.From(.5);
        // Recover the smaller-magnitude root by the product relation when
        // subtracting the discriminant would discard its significant digits.
        if (mean.Significand >= 0 && !maximum.IsZero && minimum.MagnitudeWithin(maximum.Multiply(half)))
            minimum = determinant.Divide(maximum);
        else if (mean.Significand < 0 && !minimum.IsZero && maximum.MagnitudeWithin(minimum.Multiply(half)))
            maximum = determinant.Divide(minimum);

        return (maximum, minimum);
    }
}
