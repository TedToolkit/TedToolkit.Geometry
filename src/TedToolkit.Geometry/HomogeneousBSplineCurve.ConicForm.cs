// Adapts curve_on_quadrics and conic_turn from SolidCore's surface/implicit.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    internal enum ConicFormAgreement
    {
        Matched,
        OffConic,
        InvalidTraversal,
        InvalidForm,
    }

    internal static bool MatchesConic(ICurve3d form, Frame3d frame, double xRadius, double yRadius) =>
        TryMeasureConicSweep(form, frame, xRadius, yRadius, out _);

    internal static bool TryMeasureConicSweep(ICurve3d form, Frame3d frame, double xRadius, double yRadius, out double sweep) =>
        MeasureConicForm(form, frame, xRadius, yRadius, completeLocusCheck: false, out sweep) == ConicFormAgreement.Matched;

    internal static ConicFormAgreement ClassifyNativeConicForm(ICurve3d form, Frame3d frame, double xRadius, double yRadius) =>
        MeasureConicForm(form, frame, xRadius, yRadius, completeLocusCheck: true, out _);

    private static ConicFormAgreement MeasureConicForm(ICurve3d form, Frame3d frame, double xRadius, double yRadius,
        bool completeLocusCheck, out double sweep)
    {
        sweep = 0;
        if (!(xRadius > 0 && yRadius > 0 && double.IsFinite(xRadius) && double.IsFinite(yRadius)))
            return ConicFormAgreement.InvalidForm;
        return form switch
        {
            BSplineCurve cartesian => MeasureConicForm(cartesian.Degree, cartesian.Knots, cartesian.ControlPoints,
                cartesian.Weights, default, frame, xRadius, yRadius, completeLocusCheck, out sweep),
            HomogeneousBSplineCurve homogeneous => MeasureConicForm(homogeneous.Degree, homogeneous.Knots, default,
                default, homogeneous.ControlPoints, frame, xRadius, yRadius, completeLocusCheck, out sweep),
            _ => ConicFormAgreement.InvalidForm,
        };
    }

    private static ConicFormAgreement MeasureConicForm(int degree, ReadOnlySpan<double> knots, ReadOnlySpan<Point3d> points,
        ReadOnlySpan<double> weights, ReadOnlySpan<HomogeneousPoint3d> homogeneous, Frame3d frame, double xRadius, double yRadius,
        bool completeLocusCheck, out double sweep)
    {
        sweep = 0;
        if (degree == 0)
            return ConicFormAgreement.InvalidForm;

        var planeScale = Math.Max(xRadius, yRadius);
        var normal = frame.ZAxis;
        var origin = frame.Origin;
        var pointsAreHomogeneous = points.IsEmpty;
        var local = new ProjectiveControl[points.Length + homogeneous.Length];
        for (var i = 0; i < local.Length; i++)
        {
            var weight = pointsAreHomogeneous ? homogeneous[i].Weight : weights.IsEmpty ? 1 : weights[i];
            if (!(weight > 0))
                return ConicFormAgreement.InvalidForm;
            var w = ScaledNumber.From(weight);
            var numerator = pointsAreHomogeneous ? homogeneous[i].Numerator : points[i].OffsetFrom(default);
            var x = Offset(numerator.X, origin.X, w);
            var y = Offset(numerator.Y, origin.Y, w);
            var z = Offset(numerator.Z, origin.Z, w);
            local[i] = new(Project(frame.XAxis, xRadius), Project(frame.YAxis, yRadius), Project(normal, planeScale), w);

            ScaledNumber Offset(double value, double center, ScaledNumber scale) => pointsAreHomogeneous
                ? ScaledNumber.DifferenceOfProducts(ScaledNumber.From(value), ScaledNumber.From(1), ScaledNumber.From(center), scale)
                : ScaledNumber.From(value).Subtract(ScaledNumber.From(center)).Multiply(scale);

            ScaledNumber Project(Vector3d axis, double scale) =>
                x.Multiply(ScaledNumber.From(axis.X)).Add(y.Multiply(ScaledNumber.From(axis.Y)))
                    .Add(z.Multiply(ScaledNumber.From(axis.Z))).Divide(ScaledNumber.From(scale));
        }

        var radialOrigin = double.Hypot(OriginScale(origin, frame.XAxis, xRadius), OriginScale(origin, frame.YAxis, yRadius));
        var planeOrigin = OriginScale(origin, normal, planeScale);
        var roundoff = ConicRoundoff(8.0 * (degree + 1) + 16);
        var recordPlaneLimit = 0d;
        if (completeLocusCheck)
        {
            // spine_on_offsets includes max(|O|) * max(|normal|) in the plane's absolute
            // equation scale, where O is the first Cartesian control of the native spline.
            var first = pointsAreHomogeneous ? homogeneous[0].Numerator.Divide(homogeneous[0].Weight).MaximumMagnitude
                : points[0].MaximumMagnitude;
            var limit = roundoff * normal.MaximumMagnitude * first / planeScale;
            if (double.IsFinite(limit))
                recordPlaneLimit = limit;
        }
        var measured = 0d;
        var agreement = ConicFormAgreement.Matched;
        Vector2d? previousEnd = null;
        VisitBezierSpans(knots, degree, default, local, new(knots[degree], knots[local.Length]), reversed: false, Check);
        if (agreement != ConicFormAgreement.Matched)
            return agreement;
        if (!(measured > 0))
            return ConicFormAgreement.InvalidTraversal;
        sweep = measured;
        return ConicFormAgreement.Matched;

        void Check(ProjectiveControl[] controls, ParameterInterval _)
        {
            if (agreement == ConicFormAgreement.OffConic ||
                (agreement == ConicFormAgreement.InvalidTraversal && !completeLocusCheck))
                return;
            var piece = ReadConicPiece(controls, out var height);
            if (!LiesOnConic(piece, height, radialOrigin, planeOrigin, roundoff, recordPlaneLimit))
            {
                agreement = ConicFormAgreement.OffConic;
                return;
            }

            // Native import decides locus agreement over the whole form before refusing its direction.
            if (agreement == ConicFormAgreement.InvalidTraversal)
                return;
            var first = piece[0].Cartesian;
            if (!IsFinite(first) || (previousEnd is { } end &&
                double.Hypot(end.X - first.X, end.Y - first.Y) > roundoff * (4 + radialOrigin)))
            {
                agreement = ConicFormAgreement.InvalidTraversal;
                return;
            }

            previousEnd = piece[^1].Cartesian;
            const double turnSnap = 1e-9 * Math.PI / 180;
            if (!IsFinite(previousEnd.Value) || !TryMeasureConicTurn(controls, piece, 0, ref measured) ||
                !(measured <= Math.Tau + turnSnap))
                agreement = ConicFormAgreement.InvalidTraversal;
        }
    }

    private static double OriginScale(Point3d origin, Vector3d axis, double radius) =>
        (Math.Abs(origin.X * axis.X) + Math.Abs(origin.Y * axis.Y) + Math.Abs(origin.Z * axis.Z)) / radius;

    private static ConicControl[] ReadConicPiece(ProjectiveControl[] controls, out double height)
    {
        var scale = controls[0].Weight;
        for (var i = 1; i < controls.Length; i++)
            if (!controls[i].Weight.MagnitudeWithin(scale))
                scale = controls[i].Weight;

        var piece = new ConicControl[controls.Length];
        height = 0;
        for (var i = 0; i < piece.Length; i++)
        {
            var control = controls[i];
            piece[i] = new(control.X.Divide(scale).ToDouble(), control.Y.Divide(scale).ToDouble(), control.Weight.Divide(scale).ToDouble());
            height = Math.Max(height, Math.Abs(control.Z.Divide(scale).ToDouble()));
        }
        return piece;
    }

    private static bool LiesOnConic(ConicControl[] points, double height, double radialOrigin, double planeOrigin,
        double roundoff, double recordPlaneLimit)
    {
        var radialScale = 1d;
        var smallestWeight = 1d;
        foreach (var point in points)
        {
            if (!double.IsFinite(point.X) || !double.IsFinite(point.Y) || !(point.Weight > 0))
                return false;
            radialScale = Math.Max(radialScale, double.Hypot(point.X, point.Y));
            smallestWeight = Math.Min(smallestWeight, point.Weight);
        }

        // In the conic frame the two homogeneous equations are H = 0 and X² + Y² - W² = 0.
        // Bound every coefficient, with a scale for rounding in the translated control net.
        var planeLimit = roundoff * (radialScale + planeOrigin);
        // A large coordinate can dominate the native rounding bound after registration.
        // Limit this extra allowance to 1e-12 of the conic size in Cartesian distance,
        // even for a small weight. Kernel geometry proofs retain their directional bound.
        planeLimit = Math.Max(planeLimit, Math.Min(recordPlaneLimit, 1e-12 * smallestWeight));
        var shiftError = roundoff * radialOrigin;
        var radialLimit = roundoff * (radialScale * radialScale + 1) + shiftError * (2 * radialScale + shiftError);
        if (!(height <= planeLimit) || !double.IsFinite(radialLimit))
            return false;

        var degree = points.Length - 1;
        Span<double> blend = degree < 64 ? stackalloc double[degree + 1] : new double[degree + 1];
        for (var row = 0; row <= 2 * degree; row++)
        {
            var first = SplineControlNet.FillProductWeights(degree, degree, row, blend, out var count);
            var coefficient = 0d;
            for (var i = 0; i < count; i++)
            {
                var a = points[first + i];
                var b = points[row - first - i];
                coefficient += blend[i] * (a.X * b.X + a.Y * b.Y - a.Weight * b.Weight);
            }
            if (!(Math.Abs(coefficient) <= radialLimit))
                return false;
        }
        return true;
    }

    private static bool TryMeasureConicTurn(ProjectiveControl[] controls, ConicControl[] points, int depth, ref double sweep)
    {
        var degree = points.Length - 1;
        var roundoff = ConicRoundoff(16.0 * (2.0 * degree + 2) + 32);
        var positive = true;
        var negative = true;
        var stationary = true;
        Span<double> blend = degree <= 64 ? stackalloc double[degree] : new double[degree];
        for (var row = 0; row < 2 * degree; row++)
        {
            var first = SplineControlNet.FillProductWeights(degree, degree - 1, row, blend, out var count);
            var coefficient = 0d;
            var scale = 0d;
            for (var i = 0; i < count; i++)
            {
                var a = points[first + i];
                var b = points[row - first - i];
                var c = points[row - first - i + 1];
                coefficient += blend[i] * (a.X * (c.Y - b.Y) - a.Y * (c.X - b.X));
                scale += blend[i] * (Math.Abs(a.X) * (Math.Abs(b.Y) + Math.Abs(c.Y)) +
                    Math.Abs(a.Y) * (Math.Abs(b.X) + Math.Abs(c.X)));
            }
            var limit = roundoff * scale;
            positive &= row == 0 || row == 2 * degree - 1 ? coefficient >= -limit : coefficient > limit;
            negative &= coefficient < -limit;
            stationary &= coefficient == 0;
        }

        // The sign of X Y' - Y X' is the sign of the angular velocity at positive weights.
        // An open half plane containing every control makes the end-to-end angle unambiguous.
        var start = points[0].Cartesian;
        var end = points[^1].Cartesian;
        var midX = start.X + end.X;
        var midY = start.Y + end.Y;
        var angle = Math.Atan2(start.X * end.Y - start.Y * end.X, start.X * end.X + start.Y * end.Y);
        if (positive && angle > 0 && points.All(p => p.X * midX + p.Y * midY > 0))
        {
            sweep += angle;
            return true;
        }
        if (negative || stationary || depth == 24)
            return false;

        var (left, right) = SplitBezier(controls);
        return TryMeasureConicTurn(left, ReadConicPiece(left, out _), depth + 1, ref sweep)
            && TryMeasureConicTurn(right, ReadConicPiece(right, out _), depth + 1, ref sweep);
    }

    private static double ConicRoundoff(double operations)
    {
        const double unitRoundoff = 1.1102230246251565e-16;
        var error = operations * unitRoundoff;
        return error / (1 - error);
    }

    private static bool IsFinite(Vector2d value) => double.IsFinite(value.X) && double.IsFinite(value.Y);

    private readonly record struct ConicControl(double X, double Y, double Weight)
    {
        public Vector2d Cartesian => new(X / Weight, Y / Weight);
    }
}
