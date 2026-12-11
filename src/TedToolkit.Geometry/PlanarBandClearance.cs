// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the affine contact family, corner-strip and endpoint-cap checks in
// blend/fillet_executive/session/planar_bands/family.rs.

namespace TedToolkit.Geometry;

/// <summary>A selected corner's closed strip about an infinite line on the shared face.</summary>
/// <param name="Origin">A point on the line.</param>
/// <param name="Direction">A finite nonzero tangent, of any magnitude.</param>
/// <param name="Width">The nonnegative width at the two contact bands' requested scale.</param>
public readonly record struct PlanarCornerBand(Point3d Origin, Vector3d Direction, double Width);

/// <summary>A closed endpoint tolerance ball excluded from one contact foot's path.</summary>
/// <param name="SecondFoot">Whether this cap applies to the second foot in the pair.</param>
/// <param name="Center">The endpoint of the guiding edge.</param>
/// <param name="Tolerance">The nonnegative endpoint exclusion distance.</param>
public readonly record struct PlanarBandEndpointCap(bool SecondFoot, Point3d Center, double Tolerance);

/// <summary>Checks a prepared family of parallel contact feet against selected corner bands and endpoint caps.</summary>
public static partial class PlanarBandClearance
{
    /// <summary>Checks that the contact between two evaluated feet lies strictly outside a selected corner strip.</summary>
    /// <remarks>Uses the contact scale implied by the gap between the given feet and both requested widths.</remarks>
    /// <exception cref="ArgumentException">A foot, width, or corner line is invalid.</exception>
    /// <exception cref="ArithmeticException">The exact calculation exceeds the expansion arithmetic range.</exception>
    public static bool IsOutsideCornerStrip(Point3d firstFoot, Point3d secondFoot, double firstWidth,
        double secondWidth, PlanarCornerBand corner)
    {
        ValidateFeet(firstFoot, secondFoot, firstWidth, secondWidth);
        return CornerPolynomial(ExactVector.From(firstFoot), ExactVector.From(secondFoot), default, firstWidth,
            secondWidth, corner).Constant.Sign > 0;
    }

    /// <summary>Finds a parameter strictly inside (0, 1) at which both feet clear every applicable exclusion.</summary>
    /// <param name="firstFoot">The first foot at parameter zero.</param>
    /// <param name="secondFoot">The second foot at parameter zero.</param>
    /// <param name="travel">The common displacement of both feet between parameters zero and one.</param>
    /// <param name="firstWidth">The positive requested contact width at the first foot.</param>
    /// <param name="secondWidth">The positive requested contact width at the second foot.</param>
    /// <param name="corners">The selected straight corner strips intersecting this family.</param>
    /// <param name="caps">The endpoint exclusions for this family.</param>
    /// <returns>The midpoint if retained, otherwise a representable interior parameter in the first surviving interval,
    /// or null when no real interval remains.</returns>
    /// <exception cref="ArgumentException">A point or vector is nonfinite, a direction or travel is zero, or a width or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">Expansion arithmetic exceeds its range, or the retained intervals contain no binary64 parameter.</exception>
    public static double? FindRetainedParameter(Point3d firstFoot, Point3d secondFoot, Vector3d travel,
        double firstWidth, double secondWidth, ReadOnlySpan<PlanarCornerBand> corners,
        ReadOnlySpan<PlanarBandEndpointCap> caps = default)
    {
        ValidateFeet(firstFoot, secondFoot, firstWidth, secondWidth);
        if (!travel.IsFinite || travel == default)
            throw new ArgumentException("A contact family requires finite nonzero travel.", nameof(travel));

        var first = ExactVector.From(firstFoot);
        var second = ExactVector.From(secondFoot);
        var step = ExactVector.From(travel);
        var polynomials = new List<Quadratic>(checked(corners.Length + caps.Length));
        foreach (var corner in corners)
            polynomials.Add(CornerPolynomial(first, second, step, firstWidth, secondWidth, corner));
        foreach (var cap in caps)
        {
            if (!cap.Center.IsFinite || !(cap.Tolerance >= 0 && double.IsFinite(cap.Tolerance)))
                throw new ArgumentException("An endpoint cap requires a finite center and nonnegative finite tolerance.", nameof(caps));
            var origin = (cap.SecondFoot ? second : first) - ExactVector.From(cap.Center);
            polynomials.Add(DistancePolynomial(origin, step, (Scalar)cap.Tolerance * cap.Tolerance));
        }
        return RetainedParameter(polynomials);
    }

    private static void ValidateFeet(Point3d first, Point3d second, double firstWidth, double secondWidth)
    {
        if (!first.IsFinite || !second.IsFinite ||
            !(firstWidth > 0 && double.IsFinite(firstWidth) && secondWidth > 0 && double.IsFinite(secondWidth)))
            throw new ArgumentException("The contact feet must be finite and their widths positive and finite.");
    }

    private static Quadratic CornerPolynomial(ExactVector first, ExactVector second, ExactVector step,
        double firstWidth, double secondWidth, PlanarCornerBand corner)
    {
        if (!corner.Origin.IsFinite || !corner.Direction.IsFinite || corner.Direction == default ||
            !(corner.Width >= 0 && double.IsFinite(corner.Width)))
            throw new ArgumentException("A corner strip requires a finite line and a nonnegative finite width.", nameof(corner));
        // Multiply the contact point by the total requested width to keep the weighted point exact.
        var widths = (Scalar)firstWidth + secondWidth;
        var contact = first * secondWidth + second * firstWidth - ExactVector.From(corner.Origin) * widths;
        var tangent = ExactVector.From(corner.Direction);
        var gap = second - first;
        var bound = gap.Dot(gap) * ((Scalar)corner.Width * corner.Width) * tangent.Dot(tangent);
        return DistancePolynomial(contact.Cross(tangent), (step * widths).Cross(tangent), bound);
    }

    private static Quadratic DistancePolynomial(ExactVector origin, ExactVector step, Scalar bound) =>
        new(origin.Dot(origin) - bound, 2 * origin.Dot(step), step.Dot(step));

    private readonly record struct ExactVector(Scalar X, Scalar Y, Scalar Z)
    {
        internal static ExactVector From(Point3d p) => new(p.X, p.Y, p.Z);
        internal static ExactVector From(Vector3d v) => new(v.X, v.Y, v.Z);
        internal Scalar Dot(ExactVector v) => X * v.X + Y * v.Y + Z * v.Z;
        internal ExactVector Cross(ExactVector v) => new(Y * v.Z - Z * v.Y, Z * v.X - X * v.Z, X * v.Y - Y * v.X);
        public static ExactVector operator +(ExactVector a, ExactVector b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static ExactVector operator -(ExactVector a, ExactVector b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static ExactVector operator *(ExactVector v, Scalar s) => new(v.X * s, v.Y * s, v.Z * s);
    }
}
