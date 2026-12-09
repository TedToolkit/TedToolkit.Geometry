// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the label fallback in surface/face_surface.rs and the coefficient allowance in surface/implicit.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

internal sealed partial class SolidCoreGeometryReader
{
    private static bool HasOffCylinderCorner(HomogeneousSplineSurfaceRecord form, CylinderSurfaceRecord label)
    {
        var x = new RoundedVector3d(CoordinateConversion.ReadVector(label.Frame.XAxis));
        var y = new RoundedVector3d(CoordinateConversion.ReadVector(label.Frame.YAxis));
        var axis = x.Cross(y);
        var axisSquared = axis.LengthSquared();
        var axisAllowance = 8 * (Math.BitIncrement(1) - 1);
        if (!axisSquared.IsFinite || axisSquared.Low <= 0 || (x.Length() - 1).Magnitude > axisAllowance ||
            (y.Length() - 1).Magnitude > axisAllowance || x.Dot(y).Magnitude > axisAllowance)
            return false;

        var origin = CoordinateConversion.Read(label.Frame.Origin);
        var roundedOrigin = new RoundedVector3d(origin);
        var width = form.DegreeU + 1;
        var height = form.DegreeV + 1;
        var stride = form.KnotsV.Length - height;
        var countU = form.KnotsU.Length - width;
        var radius = (RoundedInterval)label.Radius;

        // The pinned label checks the entire stored net. One exact clamped corner can refute it
        // even when the active face rectangle excludes that corner. Use only already Bézier
        // cells so neither the corner nor the bound on the cell's controls requires knot insertion.
        for (var u = 0; u <= 1; u++)
        {
            if (!HasClampedBezierEnd(form.KnotsU.AsSpan(), form.DegreeU, atMaximum: u != 0))
                continue;
            for (var v = 0; v <= 1; v++)
            {
                if (HasClampedBezierEnd(form.KnotsV.AsSpan(), form.DegreeV, atMaximum: v != 0) &&
                    IsOff(u == 0 ? 0 : countU - width, v == 0 ? 0 : stride - height, u != 0, v != 0))
                    return true;
            }
        }
        return false;

        bool IsOff(int uStart, int vStart, bool maxU, bool maxV)
        {
            var absolute = 0d;
            var maximumWeight = 0d;
            for (var i = uStart; i < uStart + width; i++)
            for (var j = vStart; j < vStart + height; j++)
            {
                var control = form.Controls[i * stride + j];
                if (!(control.Weight > 0 && double.IsFinite(control.Weight)))
                    return false;
                var numerator = CoordinateConversion.Read(control.Numerator);
                var bound = ((RoundedInterval)origin.MaximumMagnitude).TightMultiply(control.Weight)
                    .TightAdd(numerator.MaximumMagnitude);
                if (!bound.IsFinite)
                    return false;
                absolute = Math.Max(absolute, bound.High);
                maximumWeight = Math.Max(maximumWeight, control.Weight);
            }

            var uCorner = maxU ? uStart + width - 1 : uStart;
            var vCorner = maxV ? vStart + height - 1 : vStart;
            var corner = form.Controls[uCorner * stride + vCorner];
            var relative = new RoundedVector3d(CoordinateConversion.Read(corner.Numerator)) - roundedOrigin * corner.Weight;
            var radialSquared = relative.Cross(axis).LengthSquared().TightDivide(axisSquared);
            var claimedSquared = radius.TightMultiply(corner.Weight).Square();
            var difference = radialSquared.TightSubtract(claimedSquared);

            // The native quadratic test bounds its rounding by gamma(8 n + 16) times the
            // product of local and absolute term scales. Here the squared absolute scale
            // encloses both factors. Keep a wider margin for the different axis arithmetic.
            var scale = radius.TightMultiply(maximumWeight).TightAdd(absolute);
            var gamma = 8 * Math.BitIncrement(CertifiedGeometry.Gamma(8 * width * height + 16));
            var allowance = scale.Square().TightMultiply(gamma);
            return difference.IsFinite && allowance.IsFinite && allowance.High > 0 &&
                (difference.Low > allowance.High || difference.High < -allowance.High);
        }
    }

    private static bool HasClampedBezierEnd(ReadOnlySpan<double> knots, int degree, bool atMaximum)
    {
        var end = atMaximum ? knots.Length - 1 : 0;
        var inward = atMaximum ? -1 : 1;
        var boundary = knots[end];
        var nextIndex = end + (degree + 1) * inward;
        var next = knots[nextIndex];
        if (next == boundary)
            return false;
        for (var i = 1; i <= degree; i++)
            if (knots[end + i * inward] != boundary)
                return false;

        // A C0 join shares one end control, so degree copies suffice at the interior knot.
        for (var i = 1; i < degree; i++)
            if (knots[nextIndex + i * inward] != next)
                return false;
        return true;
    }
}
