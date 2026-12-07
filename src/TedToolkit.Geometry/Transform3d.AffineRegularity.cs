// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Transform::is_regular in SolidCore's math.rs.

namespace TedToolkit.Geometry;

public readonly partial record struct Transform3d
{
    /// <summary>Checks whether the map's smallest scale exceeds a fraction of its largest scale.</summary>
    /// <param name="minimumRatio">The minimum ratio of the smallest to the largest singular value.
    /// Use zero to check nonsingularity.</param>
    /// <returns>A proved result or an undecided result if the bounds cannot establish regularity.
    /// Nonfinite or non-affine coefficients and invalid ratios return <see cref="ToleranceVerdict.No"/>.</returns>
    public ToleranceVerdict CheckAffineRegularity(double minimumRatio = 1e-9)
    {
        if (!(minimumRatio >= 0 && double.IsFinite(minimumRatio)) || !HasFiniteCoefficients ||
            XRow.W != 0 || YRow.W != 0 || ZRow.W != 0 || WRow.W != 1)
            return ToleranceVerdict.No;
        var largest = LargestLinearMagnitude();
        if (largest == 0)
            return ToleranceVerdict.No;

        var exponent = -Math.ILogB(largest);
        var a = ScalePowerOfTwo(XAxis, exponent);
        var b = ScalePowerOfTwo(YAxis, exponent);
        var c = ScalePowerOfTwo(ZAxis, exponent);
        var tiny = HasTinyEntry(XAxis, a) || HasTinyEntry(YAxis, b) || HasTinyEntry(ZAxis, c);
        var determinant = a.X * (b.Y * c.Z - c.Y * b.Z)
            - b.X * (a.Y * c.Z - c.Y * a.Z)
            + c.X * (a.Y * b.Z - b.Y * a.Z);
        var detSize = Math.Abs(a.X) * (Math.Abs(b.Y * c.Z) + Math.Abs(c.Y * b.Z))
            + Math.Abs(b.X) * (Math.Abs(a.Y * c.Z) + Math.Abs(c.Y * a.Z))
            + Math.Abs(c.X) * (Math.Abs(a.Y * b.Z) + Math.Abs(b.Y * a.Z));
        var q0 = a.LengthSquared;
        var q1 = b.LengthSquared;
        var q2 = c.LengthSquared;
        // Frobenius bounds for the matrix and its cofactors bound the denominator of the scale ratio.
        var floor = minimumRatio * Math.Sqrt((q0 + q1 + q2) * (q0 * q1 + q0 * q2 + q1 * q2));
        var gap = Math.Abs(determinant) - floor;
        var error = CertifiedGeometry.Gamma(5) * detSize * (1 + CertifiedGeometry.Gamma(8))
            + CertifiedGeometry.Gamma(15) * floor + minimumRatio * 1e-150
            + CertifiedGeometry.Gamma(1) * Math.Abs(gap) + (tiny ? 256 * double.Epsilon : 0);
        if (new BoundedScalar(gap, error).Above(0) == ToleranceVerdict.Yes)
            return ToleranceVerdict.Yes;

        var qMin = Math.Min(q0, Math.Min(q1, q2));
        var qMax = Math.Max(q0, Math.Max(q1, q2));
        var thin = minimumRatio * minimumRatio * qMax * (1 - CertifiedGeometry.Gamma(8)) - 1e-320
            > qMin * (1 + CertifiedGeometry.Gamma(4)) + 1e-320;
        return thin || detSize == 0 && !tiny ? ToleranceVerdict.No : ToleranceVerdict.Undecided;
    }

    /// <summary>Inverts an affine map whose regularity can be proved at the specified scale ratio.</summary>
    /// <param name="inverse">The inverse on success.</param>
    /// <param name="minimumRatio">The minimum ratio of the smallest to the largest singular value.</param>
    /// <returns>True when the map is proved regular and its inverse has finite coefficients.</returns>
    public bool TryInvertRegularAffine(out Transform3d inverse, double minimumRatio = 1e-9)
    {
        inverse = default;
        if (CheckAffineRegularity(minimumRatio) != ToleranceVerdict.Yes)
            return false;

        // Inverting the normalized linear part keeps otherwise representable uniform scales
        // from overflowing or underflowing the determinant.
        var exponent = -Math.ILogB(LargestLinearMagnitude());
        var normalized = new Transform3d(default, ScalePowerOfTwo(XAxis, exponent),
            ScalePowerOfTwo(YAxis, exponent), ScalePowerOfTwo(ZAxis, exponent));
        if (!normalized.TryInvertAffine(out var unitInverse))
            return false;
        var linear = new Transform3d(default, ScalePowerOfTwo(unitInverse.XAxis, exponent),
            ScalePowerOfTwo(unitInverse.YAxis, exponent), ScalePowerOfTwo(unitInverse.ZAxis, exponent));
        var result = linear.WithOrigin(linear.Transform(Vector(Origin)).Scale(-1).AsPoint());
        if (!result.HasFiniteCoefficients)
            return false;
        inverse = result;
        return true;
    }

    private double LargestLinearMagnitude() => Math.Max(XAxis.MaximumMagnitude, Math.Max(YAxis.MaximumMagnitude, ZAxis.MaximumMagnitude));

    private static Vector3d ScalePowerOfTwo(Vector3d vector, int exponent) =>
        new(Math.ScaleB(vector.X, exponent), Math.ScaleB(vector.Y, exponent), Math.ScaleB(vector.Z, exponent));

    private static bool HasTinyEntry(Vector3d original, Vector3d scaled) =>
        original.X != 0 && Math.Abs(scaled.X) < 1e-100 ||
        original.Y != 0 && Math.Abs(scaled.Y) < 1e-100 ||
        original.Z != 0 && Math.Abs(scaled.Z) < 1e-100;
}
