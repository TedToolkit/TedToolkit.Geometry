// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Plane::box_margin in surface/plane/cover.rs.

namespace TedToolkit.Geometry;

public sealed partial class PlanarSurface3d
{
    /// <summary>Encloses the least signed margin from the box corner projections to the four rectangle sides.</summary>
    /// <param name="box">The finite closed box in model space.</param>
    /// <param name="domain">The finite closed UV rectangle on the plane.</param>
    /// <returns>Outward-rounded lower and upper bounds for the margin in model units.</returns>
    /// <remarks>
    /// A negative margin means a corner projection lies outside. The lower bound can be compared
    /// directly to a permitted negative tolerance to establish coverage. Skew axes measure distance
    /// perpendicular to each side in the plane. Infinite bounds indicate insufficient numeric enclosure.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The box or rectangle is invalid or unbounded.</exception>
    public (double Lower, double Upper) GetBoxCoverageMargin(Bounds3d box, Bounds2d domain)
    {
        if (!(box.IsValid && box.IsBounded && box.Min.IsFinite && box.Max.IsFinite))
            throw new ArgumentOutOfRangeException(nameof(box));
        ValidateRectangle(domain, nameof(domain));
        var u = new RoundedVector3d(AxisU);
        var v = new RoundedVector3d(AxisV);
        var scaledU = u / AxisU.MaximumMagnitude;
        var scaledV = v / AxisV.MaximumMagnitude;
        var normal = scaledU.Cross(scaledV);
        var inwardU = scaledV.Cross(normal);
        var inwardV = normal.Cross(scaledU);
        var lengthU = inwardU.Length();
        var lengthV = inwardV.Length();
        if (!(lengthU.Low > 0 && lengthV.Low > 0))
            return (double.NegativeInfinity, double.PositiveInfinity);
        inwardU /= lengthU;
        inwardV /= lengthV;
        var scaleU = Dot(inwardU, u);
        var scaleV = Dot(inwardV, v);
        var origin = new RoundedVector3d(Origin);
        var lower = double.PositiveInfinity;
        var upper = double.PositiveInfinity;
        for (var index = 0; index < 8; index++)
        {
            var corner = new Point3d((index & 1) == 0 ? box.Min.X : box.Max.X,
                (index & 2) == 0 ? box.Min.Y : box.Max.Y, (index & 4) == 0 ? box.Min.Z : box.Max.Z);
            var offset = new RoundedVector3d(corner) - origin;
            var alongU = Dot(inwardU, offset);
            var alongV = Dot(inwardV, offset);
            Include(alongU - scaleU * domain.Min.X);
            Include(scaleU * domain.Max.X - alongU);
            Include(alongV - scaleV * domain.Min.Y);
            Include(scaleV * domain.Max.Y - alongV);
        }
        return double.IsFinite(lower) && double.IsFinite(upper) ? (lower, upper)
            : (double.NegativeInfinity, double.PositiveInfinity);

        void Include(RoundedInterval interval)
        {
            lower = Math.Min(lower, interval.Low);
            upper = Math.Min(upper, interval.High);
        }

        static RoundedInterval Dot(RoundedVector3d a, RoundedVector3d b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    }
}
