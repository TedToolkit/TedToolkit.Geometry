// Adapts gn_form, gn_area_sum and gn_equal_area_w_solve in SolidCore's blend/fillet_section. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>An exact high-order section extruded along the common spine of two planes.</summary>
public sealed class HighOrderPlanarRoundPatch
{
    internal HighOrderPlanarRoundPatch(BSplineSurface surface, BSplineCurve section,
        LineSegment3d firstRail, LineSegment3d secondRail, LineSegment3d centerline,
        int order, double thumbweight)
    {
        Surface = surface;
        Section = section;
        FirstRail = firstRail;
        SecondRail = secondRail;
        Centerline = centerline;
        Order = order;
        Thumbweight = thumbweight;
    }

    /// <summary>Gets the rational patch, with physical spine distance in U and the section parameter in V.</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the rational Bézier section at the start of the spine.</summary>
    public BSplineCurve Section { get; }

    /// <summary>Gets the first plane's tangency line, in increasing U order.</summary>
    public LineSegment3d FirstRail { get; }

    /// <summary>Gets the second plane's tangency line, in increasing U order.</summary>
    public LineSegment3d SecondRail { get; }

    /// <summary>Gets the line traveled by the ball center.</summary>
    public LineSegment3d Centerline { get; }

    /// <summary>Gets the requested contact order of the section construction.</summary>
    public int Order { get; }

    /// <summary>Gets the resolved shape weight, including when selected by equal area.</summary>
    public double Thumbweight { get; }

    /// <summary>Constructs an open B-rep sheet with the four exact spline edges of the patch.</summary>
    public Brep ToBrep() => BrepPrimitives.CreateRectangularSplineSheet(Surface, null);
}

public static partial class ExactRoundBuilder
{
    private const int HighOrderSectionMin = 2;
    private const int HighOrderSectionMax = 4;
    private const int SectionAreaIntervals = 2048;

    /// <summary>Builds the rational Bézier round section through two support stations.</summary>
    /// <param name="firstPoint">The contact at the first rail, at section parameter zero.</param>
    /// <param name="firstDerivatives">Orders 1 through n of the first foot with respect to the offset-radius multiplier at one.</param>
    /// <param name="secondPoint">The contact at the second rail, at section parameter one.</param>
    /// <param name="secondDerivatives">Orders 1 through n of the second foot with respect to the same multiplier.</param>
    /// <param name="thumbweight">The finite shape weight below one.</param>
    /// <returns>The exact rational Bézier section of degree 3n + 1 on [0, 1].</returns>
    /// <remarks>Pass the derivatives of the contact construction, including the normal component
    /// at the highest order when the supporting face fixes only that component. The method converts derivatives
    /// to Taylor coefficients before applying the two rail reparameterizations.</remarks>
    /// <exception cref="ArgumentException">A point or derivative is nonfinite, or the two derivative counts differ.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The contact order is outside 2 through 4 or the shape weight is invalid.</exception>
    /// <exception cref="ArithmeticException">The resulting control net cannot be represented by a positive-weight spline.</exception>
    public static BSplineCurve CreateHighOrderSection(Point3d firstPoint, ReadOnlySpan<Vector3d> firstDerivatives,
        Point3d secondPoint, ReadOnlySpan<Vector3d> secondDerivatives, double thumbweight)
    {
        var order = firstDerivatives.Length;
        ValidateSectionOrder(order);
        ValidateThumbweight(thumbweight);
        if (secondDerivatives.Length != order)
            throw new ArgumentException("The two supports require the same derivative orders.", nameof(secondDerivatives));
        if (!firstPoint.IsFinite || !secondPoint.IsFinite)
            throw new ArgumentException("The rail points must be finite.");
        foreach (var derivative in firstDerivatives)
            if (!derivative.IsFinite)
                throw new ArgumentException("The rail derivatives must be finite.", nameof(firstDerivatives));
        foreach (var derivative in secondDerivatives)
            if (!derivative.IsFinite)
                throw new ArgumentException("The rail derivatives must be finite.", nameof(secondDerivatives));

        var firstBlend = new double[order + 2];
        var secondBlend = new double[order + 2];
        var combined = new double[order + 2];
        firstBlend[0] = combined[0] = 1;
        secondBlend[^1] = combined[^1] = 1;
        // Scale both linear denominators and the reparameterized increments by the same factor.
        var scale = Math.Max(1, 1 - thumbweight);
        double[] firstDenominator = [(1 - thumbweight) / scale, 1 / scale];
        double[] secondDenominator = [1 / scale, (1 - thumbweight) / scale];
        var firstPower = SectionBernsteinPower(firstDenominator, order);
        var secondPower = SectionBernsteinPower(secondDenominator, order);
        var weights = BernsteinPolynomial.Multiply(BernsteinPolynomial.Multiply(combined, firstPower), secondPower);
        var numerators = new Vector3d[weights.Length];
        AccumulateSectionRail(numerators, default, firstDerivatives, BernsteinPolynomial.Multiply(firstBlend, secondPower),
            firstDenominator, [0, -1 / scale]);
        AccumulateSectionRail(numerators, secondPoint.OffsetFrom(firstPoint), secondDerivatives,
            BernsteinPolynomial.Multiply(secondBlend, firstPower), secondDenominator, [-1 / scale, 0]);

        var points = new Point3d[weights.Length];
        for (var i = 0; i < points.Length; i++)
        {
            if (!(weights[i] > 0 && double.IsFinite(weights[i])))
                throw new ArithmeticException("The section's Bézier weight is outside the representable range.");
            points[i] = firstPoint.Along(numerators[i].Divide(weights[i]), 1);
            if (!points[i].IsFinite)
                throw new ArithmeticException("The section's Bézier control is outside the representable range.");
        }
        points[0] = firstPoint;
        points[^1] = secondPoint;
        var knots = new double[2 * points.Length];
        knots.AsSpan(points.Length).Fill(1);
        return new(points.Length - 1, points, knots, weights);
    }

    /// <summary>Computes the shape weight that removes the same area as the rolling ball's circular section.</summary>
    /// <param name="order">The contact order, from two through four.</param>
    /// <param name="wedgeAngleRadians">The interior angle between the two supports, strictly between zero and π.</param>
    /// <returns>The resolved finite shape weight below one.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The order, wedge angle, or its equal-area root is outside the supported interval.</exception>
    public static double GetEqualAreaThumbweight(int order, double wedgeAngleRadians)
    {
        ValidateSectionOrder(order);
        if (!(wedgeAngleRadians > 0 && wedgeAngleRadians < Math.PI))
            throw new ArgumentOutOfRangeException(nameof(wedgeAngleRadians));
        var u = .5 * (Math.PI - wedgeAngleRadians);
        var target = ReadCircleAreaTarget(u);
        var lo = -1d;
        var hi = 1 - 1e-9;
        var bracketed = target >= ReadSectionAreaIntegral(order, hi);
        while (bracketed && ReadSectionAreaIntegral(order, lo) < target)
        {
            hi = lo;
            lo = 2 * lo - 1;
            bracketed = lo >= -1e3;
        }
        if (!bracketed)
            throw new ArgumentOutOfRangeException(nameof(wedgeAngleRadians), "No equal-area weight is bracketed for the wedge.");
        for (var i = 0; i < 200 && hi - lo > 1e-15 * (1 - lo); i++)
        {
            var mid = .5 * (lo + hi);
            if (ReadSectionAreaIntegral(order, mid) > target)
                lo = mid;
            else
                hi = mid;
        }
        return .5 * (lo + hi);
    }

    /// <summary>Constructs an exact high-order rolling-ball patch on two planar supports.</summary>
    /// <param name="first">The first plane and its signed displacement toward the ball center.</param>
    /// <param name="second">The second plane and an offset of the same magnitude.</param>
    /// <param name="startHint">The finite point whose projection starts the spine segment.</param>
    /// <param name="endHint">The finite point whose projection ends the spine segment.</param>
    /// <param name="order">The contact order, from two through four.</param>
    /// <param name="patch">The exact patch on success.</param>
    /// <param name="thumbweight">A finite shape weight below one, or null for the wedge's equal-area weight.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for positioning the rails.</param>
    /// <returns>True when the planes, offset and projected length give a representable round.</returns>
    /// <exception cref="ArgumentException">A hint or the pair of offsets is invalid.</exception>
    /// <exception cref="ArgumentNullException">A support surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The order, tolerance, or explicit thumbweight is invalid.</exception>
    public static bool TryCreateHighOrderPlanarRound(RollingBallSupport first, RollingBallSupport second,
        Point3d startHint, Point3d endHint, int order, [NotNullWhen(true)] out HighOrderPlanarRoundPatch? patch,
        double? thumbweight = null, double tolerance = 1e-8)
    {
        ValidateSectionOrder(order);
        if (thumbweight is { } specified)
            ValidateThumbweight(specified);
        var radius = ValidateRoundOffsets(first, second, tolerance);
        if (!startHint.IsFinite || !endHint.IsFinite)
            throw new ArgumentException("Both centerline hints must be finite.");
        patch = null;
        if (!TryReadSupport(first, out var a) || !a.IsPlane || !TryReadSupport(second, out var b) || !b.IsPlane ||
            !TryLocateStraightRound(a, b, startHint, endHint, radius, tolerance, out var geometry) ||
            !TryReadSpine(a with { Offset = 0 }, b with { Offset = 0 }, geometry.Centerline.Start, out var edge))
            return false;

        var sweep = Math.Abs(geometry.Turn);
        if (!(sweep > 0 && sweep < Math.PI))
            return false;
        double weight;
        try
        {
            weight = thumbweight ?? GetEqualAreaThumbweight(order, Math.PI - sweep);
        }
        catch (ArgumentOutOfRangeException)
        {
            return false;
        }
        try
        {
            Span<Vector3d> firstJet = stackalloc Vector3d[HighOrderSectionMax];
            Span<Vector3d> secondJet = stackalloc Vector3d[HighOrderSectionMax];
            firstJet.Clear();
            secondJet.Clear();
            // At radius multiplier zero, both planar feet meet the unrounded edge in this section.
            var (centerline, firstRail, secondRail, direction, _, _, length) = geometry;
            firstJet[0] = firstRail.Start.OffsetFrom(edge.Origin);
            secondJet[0] = secondRail.Start.OffsetFrom(edge.Origin);
            if (!firstJet[0].IsFinite || !secondJet[0].IsFinite)
                return false;
            var section = CreateHighOrderSection(firstRail.Start, firstJet[..order], secondRail.Start, secondJet[..order], weight);
            var form = BSplineSurface.CreateParameterizedExtrusion(section, direction, new(0, length)).SwapUV();
            if (!RailMatches(form, firstRail, 0, tolerance) || !RailMatches(form, secondRail, 1, tolerance))
                return false;
            patch = new(form, section, firstRail, secondRail, centerline, order, weight);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static void AccumulateSectionRail(Span<Vector3d> numerator, Vector3d relativePoint,
        ReadOnlySpan<Vector3d> derivatives, double[] railBlend, double[] denominator, double[] step)
    {
        var order = derivatives.Length;
        var factorial = 1d;
        for (var k = 0; k <= order; k++)
        {
            if (k > 0)
                factorial *= k;
            var jet = k == 0 ? relativePoint : derivatives[k - 1].Divide(factorial);
            if (jet == default)
                continue;
            var factor = BernsteinPolynomial.Multiply(SectionBernsteinPower(step, k), SectionBernsteinPower(denominator, order - k));
            var coefficients = BernsteinPolynomial.Multiply(railBlend, factor);
            for (var j = 0; j < numerator.Length; j++)
                numerator[j] = numerator[j].Add(jet.Scale(coefficients[j]));
        }
    }

    private static double[] SectionBernsteinPower(double[] coefficients, int exponent)
    {
        double[] result = [1];
        for (var i = 0; i < exponent; i++)
            result = BernsteinPolynomial.Multiply(result, coefficients);
        return result;
    }

    private static double ReadCircleAreaTarget(double halfAngle, bool differentiate = false)
    {
        var (sin, cos) = Math.SinCos(halfAngle);
        if (halfAngle < 1e-3)
        {
            // Remove u³ before evaluating the target of a nearly flat wedge.
            var square = halfAngle * halfAngle;
            if (differentiate)
                return halfAngle * (4d / 15 + square * (8d / 63));
            var sinc = sin / halfAngle;
            return (1d / 3 - square * (1d / 30 - square * (1d / 840 - square / 45360))) / (sinc * sinc * sinc);
        }
        var target = (sin - halfAngle * cos) / (sin * sin * sin);
        return differentiate ? (halfAngle - 3 * target * sin * cos) / (sin * sin) : target;
    }

    private static double ReadSectionAreaIntegral(int order, double weight, bool differentiate = false)
    {
        var sum = 0d;
        for (var i = 0; i <= SectionAreaIntervals; i++)
        {
            var t = (double)i / SectionAreaIntervals;
            var u = 1 - t;
            var tn = 1d;
            var un = 1d;
            for (var j = 0; j <= order; j++)
            {
                tn *= t;
                un *= u;
            }
            var d = un + tn;
            var v = 1 - weight;
            var d1 = v + weight * t;
            var d2 = 1 - weight * t;
            var bracket = (order + 2d) * d1 * d2 + t * u * weight * (2 - weight);
            var denominator = d * d * d1 * d1 * d2 * d2;
            var integrand = v * v * tn * un * bracket / denominator;
            if (differentiate)
            {
                var slope = -(order + 2d) * (u * d2 + t * d1) + 2 * t * u * v;
                integrand = tn * un * (v * v * slope - 2 * v * bracket) / denominator +
                    2 * integrand * (u / d1 + t / d2);
            }
            var coefficient = i == 0 || i == SectionAreaIntervals ? 1 : (i & 1) == 1 ? 4 : 2;
            sum += coefficient * integrand;
        }
        return sum / (3 * SectionAreaIntervals);
    }

    private static void ValidateSectionOrder(int order)
    {
        if (order is < HighOrderSectionMin or > HighOrderSectionMax)
            throw new ArgumentOutOfRangeException(nameof(order), "The round section order must be between two and four.");
    }

    private static void ValidateThumbweight(double thumbweight)
    {
        if (!(double.IsFinite(thumbweight) && thumbweight < 1))
            throw new ArgumentOutOfRangeException(nameof(thumbweight), "The section shape weight must be finite and below one.");
    }
}
