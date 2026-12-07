// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's prism/recognition.rs.

namespace TedToolkit.Geometry;

/// <summary>A circle in planar profile coordinates.</summary>
/// <param name="Center">The circle center.</param>
/// <param name="Radius">The positive radius.</param>
public readonly record struct ProfileCircle(Point2d Center, double Radius);

/// <summary>An ellipse in planar profile coordinates.</summary>
/// <param name="Center">The ellipse center.</param>
/// <param name="MajorSemiAxis">The directed major semiaxis.</param>
/// <param name="AxisRatio">The positive minor-to-major radius ratio.</param>
public readonly record struct ProfileEllipse(Point2d Center, Vector2d MajorSemiAxis, double AxisRatio);

/// <summary>An ellipse swept between two directed parameters, in radians.</summary>
/// <param name="Ellipse">The ellipse supporting the arc. The minor direction is 90 degrees counterclockwise from the major.</param>
/// <param name="StartAngleRadians">The unwrapped starting parameter.</param>
/// <param name="EndAngleRadians">The unwrapped ending parameter, smaller than the start for clockwise arcs.</param>
public readonly record struct ProfileEllipseArc(ProfileEllipse Ellipse, double StartAngleRadians, double EndAngleRadians);

/// <summary>Recognizes round profiles from their stored data and arithmetic bounds.</summary>
public static partial class PlanarProfileRecognition
{
    private const double QuarterWeight = .707106781186547524400844362104849039;

    /// <summary>Recognizes one uninterrupted circular turn in the supplied loop.</summary>
    /// <param name="loop">The stored circular arc segments, in either consistent orientation.</param>
    /// <returns>The common circle or null if the support, winding, or phase cannot be proved.</returns>
    /// <exception cref="ArgumentNullException">The loop is null.</exception>
    public static ProfileCircle? RecognizeCircle(PlanarProfileLoop loop)
    {
        ArgumentNullException.ThrowIfNull(loop);
        if (loop.Segments.IsEmpty || loop.Segments[0] is not ProfileArc first ||
            !IsFinite(first.Center) || !(first.Radius > 0 && double.IsFinite(first.Radius)))
            return null;
        var anchor = first.StartAngleRadians;
        var anchorIndex = 0;
        for (var i = 0; i < loop.Segments.Length; i++)
        {
            if (loop.Segments[i] is not ProfileArc arc || arc.Center != first.Center || arc.Radius != first.Radius ||
                !double.IsFinite(arc.StartAngleRadians) || !(Math.Abs(arc.SweepRadians) is > 0 and <= Math.Tau) ||
                Math.Sign(arc.SweepRadians) != Math.Sign(first.SweepRadians) ||
                arc.StartAngleRadians + arc.SweepRadians == arc.StartAngleRadians)
                return null;
            if (arc.StartAngleRadians < anchor)
                (anchor, anchorIndex) = (arc.StartAngleRadians, i);
        }

        // Anchor one stored start and use a single accumulated phase for every join.
        var origin = new AngleCell(anchor, 0);
        var turn = AngleCell.Read(Math.Tau);
        var total = default(AngleCell);
        for (var i = 0; i < loop.Segments.Length; i++)
        {
            var arc = (ProfileArc)loop.Segments[(anchorIndex + i) % loop.Segments.Length];
            var actual = i == 0 ? default : AngleCell.Read(arc.StartAngleRadians) - origin;
            var gap = actual - total;
            var wraps = Math.Round(gap.Value / Math.Tau, MidpointRounding.AwayFromZero);
            if (!double.IsFinite(wraps) || wraps + 1 == wraps || wraps - 1 == wraps)
                return null;
            var residual = gap - turn.TimesInteger(wraps);
            if (residual.Radius >= Math.Abs(arc.SweepRadians) * .5 || !residual.ContainsZero)
                return null;
            total += AngleCell.Read(arc.SweepRadians);
        }
        var closure = total - AngleCell.Read(Math.CopySign(Math.Tau, first.SweepRadians));
        return closure.Radius < Math.PI && closure.ContainsZero ? new(first.Center, first.Radius) : null;
    }

    /// <summary>Recognizes one ellipse turn from the loop's exact rational quadratic definitions.</summary>
    /// <param name="loop">The ordered conics forming the proposed ellipse.</param>
    /// <returns>The certified common ellipse or null for an unsupported or undecidable loop.</returns>
    /// <remarks>Quarter arcs share one parallelogram. Other partitions must reconstruct one support within
    /// the stored weights' and locally scaled control points' rounding cells.</remarks>
    /// <exception cref="ArgumentNullException">The loop is null.</exception>
    public static ProfileEllipse? RecognizeEllipse(PlanarProfileLoop loop)
    {
        ArgumentNullException.ThrowIfNull(loop);
        try
        {
            return loop.Segments.Length == 4 && loop.Segments.All(s => s is ProfileConic { Weight: QuarterWeight })
                ? RecognizeQuarterEllipse(loop) : RecognizeGeneralEllipse(loop);
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    /// <summary>Recognizes the directed arc of an ellipse represented by one rational quadratic.</summary>
    /// <param name="segment">The stored conic with endpoint weights of one.</param>
    /// <returns>The support and directed parameters, or null if they cannot be resolved at the local precision.</returns>
    /// <exception cref="ArgumentNullException">The conic is null.</exception>
    public static ProfileEllipseArc? RecognizeEllipseArc(ProfileConic segment)
    {
        ArgumentNullException.ThrowIfNull(segment);
        var (a, apex, b, w) = (segment.Start, segment.Apex, segment.End, segment.Weight);
        if (!IsFinite(a) || !IsFinite(apex) || !IsFinite(b) || !IsEllipticWeight(w))
            return null;
        try
        {
            var middle = Midpoint(a, b);
            var factor = w * w / (1 - w * w);
            var center = middle.Along(apex.OffsetFrom(middle), -factor);
            var left = middle.OffsetFrom(center);
            var right = b.OffsetFrom(middle);
            if (!IsFinite(center) || !CheckConicComponent(a.X, apex.X, b.X, factor, left.X, right.X) ||
                !CheckConicComponent(a.Y, apex.Y, b.Y, factor, left.Y, right.Y))
                return null;
            var alpha = Math.Acos(w);
            var sine = Math.Sin(alpha);
            var u = new Vector2d(left.X / w, left.Y / w);
            var v = new Vector2d(right.X / sine, right.Y / sine);
            if (Math.Abs(u.Cross(v)) < 1e-18 || GetAxes(u, v) is not { } axes || Hypot(axes.Major) <= 1e-12)
                return null;
            var ccw = axes.Major.Cross(axes.Minor) > 0;
            return ccw ? new(new(center, axes.Major, axes.Ratio), -alpha - axes.Angle, alpha - axes.Angle) :
                new(new(center, axes.Major, axes.Ratio), axes.Angle + alpha, axes.Angle - alpha);
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    /// <summary>Reads the single directed turn of points already known to lie on one round wall.</summary>
    /// <param name="points">At least three perimeter points, in traversal order, without a closing duplicate.</param>
    /// <param name="center">The center of the admitted circular support.</param>
    /// <returns>One signed turn in radians, or null for an ambiguous, reversing, or multiply wound walk.</returns>
    public static double? GetRoundWallTurn(ReadOnlySpan<Point2d> points, Point2d center)
    {
        if (points.Length is < 3 or > 200_000 || !IsFinite(center))
            return null;
        var direction = 0;
        var winding = 0;
        for (var i = 0; i < points.Length; i++)
        {
            var a = points[i].OffsetFrom(center);
            var b = points[(i + 1) % points.Length].OffsetFrom(center);
            if (!IsFinite(a) || !IsFinite(b))
                return null;
            var delta = (Math.Atan2(b.Y, b.X) - Math.Atan2(a.Y, a.X) + Math.PI) % Math.Tau;
            if (delta < 0)
                delta += Math.Tau;
            var angle = delta - Math.PI;
            if (!(Math.Abs(angle) is > 0 and < Math.PI))
                return null;
            var sign = Math.Sign(angle);
            if (direction != 0 && sign != direction)
                return null;
            direction = sign;
            var cross = a.Cross(b);
            if (!double.IsFinite(cross))
                return null;
            if (a.Y <= 0 && b.Y > 0 && cross > 0)
                winding++;
            else if (a.Y > 0 && b.Y <= 0 && cross < 0)
                winding--;
        }
        return direction == winding ? Math.Tau * direction : null;
    }

    private static bool CheckConicComponent(double a, double apex, double b, double factor, double left, double right)
    {
        var da = a - apex;
        var db = b - apex;
        var sum = da + db;
        var midpoint = sum * .5;
        var product = -midpoint * factor;
        var center = midpoint - product;
        var differenceError = BoundAdd(RoundingRadius(da), RoundingRadius(db));
        var midpointError = BoundAdd(BoundMultiply(BoundAdd(differenceError, RoundingRadius(sum)), .5), RoundingRadius(midpoint));
        var productError = BoundAdd(BoundMultiply(midpointError, Math.Abs(factor)), RoundingRadius(product));
        var centerError = BoundAdd(BoundAdd(midpointError, productError), RoundingRadius(center));
        var leftBudget = BoundAdd(BoundAdd(midpointError, centerError), RoundingRadius(midpoint - center));
        var rightBudget = BoundAdd(BoundAdd(RoundingRadius(db), midpointError), RoundingRadius(db - midpoint));
        var exactMidpoint = (EllipseScalar.Exact(a) + EllipseScalar.Exact(b)).ExactHalf();
        var exactChord = (EllipseScalar.Exact(b) - EllipseScalar.Exact(a)).ExactHalf();
        var exactLeft = (EllipseScalar.Exact(apex) - exactMidpoint) * EllipseScalar.Exact(factor);
        return (exactLeft - EllipseScalar.Exact(left)).Fits(leftBudget) && (exactChord - EllipseScalar.Exact(right)).Fits(rightBudget);
    }

    private static (Vector2d Major, Vector2d Minor, double Ratio, double Angle)? GetAxes(Vector2d u, Vector2d v)
    {
        var (uu, uv, vv) = (u.Dot(u), u.Dot(v), v.Dot(v));
        var cross = u.Cross(v);
        if (!(IsFinite(u) && IsFinite(v) && double.IsFinite(2 * uv) && double.IsFinite(uu - vv) &&
              double.IsFinite(cross) && cross != 0))
            return null;
        var angle = .5 * Math.Atan2(2 * uv, uu - vv);
        var (sine, cosine) = Math.SinCos(angle);
        var major = u * cosine + v * sine;
        var minor = v * cosine - u * sine;
        var ratio = Hypot(minor) / Hypot(major);
        return IsFinite(major) && IsFinite(minor) && ratio is > 0 and <= 1 ? (major, minor, ratio, angle) : null;
    }

    private static bool IsEllipticWeight(double weight) => weight is > 1e-9 and < (1 - 1e-6);
    private static bool IsFinite(Point2d p) => double.IsFinite(p.X) && double.IsFinite(p.Y);
    private static bool IsFinite(Vector2d p) => double.IsFinite(p.X) && double.IsFinite(p.Y);
    private static double Hypot(Vector2d p) => double.Hypot(p.X, p.Y);
    private static Point2d Midpoint(Point2d a, Point2d b) => new((a.X + b.X) * .5, (a.Y + b.Y) * .5);
    private static Vector2d CanonicalAxis(Vector2d axis) => axis.X < 0 || (axis.X == 0 && axis.Y < 0) ? -axis : axis;

    private readonly record struct AngleCell(double Value, double Radius)
    {
        internal bool ContainsZero => double.IsFinite(Value) && double.IsFinite(Radius) && Math.Abs(Value) <= Radius;
        internal static AngleCell Read(double value) => new(value, RoundingRadius(value));
        internal AngleCell TimesInteger(double factor)
        {
            var value = Value * factor;
            return new(value, Math.BitIncrement(Math.BitIncrement(Radius * Math.Abs(factor)) + RoundingRadius(value)));
        }
        public static AngleCell operator +(AngleCell a, AngleCell b)
        {
            var value = a.Value + b.Value;
            return new(value, Math.BitIncrement(Math.BitIncrement(a.Radius + b.Radius) + RoundingRadius(value)));
        }
        public static AngleCell operator -(AngleCell a, AngleCell b) => a + new AngleCell(-b.Value, b.Radius);
    }
}
