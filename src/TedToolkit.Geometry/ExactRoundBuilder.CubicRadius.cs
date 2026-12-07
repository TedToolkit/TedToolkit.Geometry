// Adapts the touch-circle and span certification in SolidCore's blend/fillet_section. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A cubic Bézier radius law over a straight edge.</summary>
/// <param name="Start">The starting radius.</param>
/// <param name="FirstControl">The radius control adjacent to the start.</param>
/// <param name="SecondControl">The radius control adjacent to the end.</param>
/// <param name="End">The ending radius.</param>
public readonly record struct CubicRadiusLaw(double Start, double FirstControl, double SecondControl, double End)
{
    internal double Maximum => Math.Max(Math.Max(Start, FirstControl), Math.Max(SecondControl, End));
    internal double Minimum => Math.Min(Math.Min(Start, FirstControl), Math.Min(SecondControl, End));
    internal double MinimumPositive => Math.Min(Math.Min(Start == 0 ? double.PositiveInfinity : Start,
        End == 0 ? double.PositiveInfinity : End), Math.Min(FirstControl, SecondControl));
}

/// <summary>A rational approximation to a rolling-ball envelope with a piecewise cubic radius law.</summary>
public sealed class CubicRadiusRoundPatch
{
    internal CubicRadiusRoundPatch(BSplineSurface surface, double errorBound)
    {
        Surface = surface;
        EnvelopeErrorBound = errorBound;
    }

    /// <summary>Gets the fitted surface. U is the rolling-ball station along the sharp edge. V runs between the two rails.</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the model-space bound from the weight residual and the coordinate roundoff allowance.</summary>
    public double EnvelopeErrorBound { get; }

    /// <summary>Creates an open sheet with the two touch-circle sections and the exact piecewise cubic contact rails.</summary>
    public Brep ToBrep() => BrepPrimitives.CreateRoundEnvelopeSheet(Surface, null);
}

public static partial class ExactRoundBuilder
{
    /// <summary>Rounds a straight edge with a cubic radius law.</summary>
    /// <param name="body">A rectangular solid, or a planar solid with a taper at either or both endpoints.</param>
    /// <param name="edge">The edge ID in the input snapshot.</param>
    /// <param name="law">The four Bézier control radii in edge start-to-end order. Either endpoint may equal zero.</param>
    /// <param name="rounded">The closed solid with the original planar end faces, on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for recognizing the box and fitting the envelope.</param>
    /// <returns>False if the requested envelope or its trims do not fit the box at the given tolerance.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID, radius, or tolerance is invalid.</exception>
    public static bool TryRoundEdge(Brep body, BrepEdgeId edge, CubicRadiusLaw law,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(body);
        ValidateCubicLaw(law, tolerance);
        return TryRoundWithCubicLaw(body, edge, [new(law)], law.MinimumPositive, law.Maximum, out rounded, tolerance);
    }

    /// <summary>Rounds a straight edge using a cubic B-spline radius law.</summary>
    /// <param name="body">A rectangular solid, or a planar solid with a taper at either or both endpoints.</param>
    /// <param name="edge">The edge ID in the input snapshot.</param>
    /// <param name="law">The law in edge start-to-end order.</param>
    /// <param name="rounded">The closed solid with the original planar end faces, on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the box and fitted envelope.</param>
    /// <returns>False if the requested envelope or its trims do not fit the box at the given tolerance.</returns>
    /// <remarks>A zero endpoint keeps its original vertex on a planar solid. An endpoint with positive radius must have a perpendicular end plane at a three-edge corner.</remarks>
    /// <exception cref="ArgumentNullException">The body or law is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or tolerance is invalid.</exception>
    public static bool TryRoundEdgeWithSplineRadius(Brep body, BrepEdgeId edge, CubicBSplineRadiusLaw law,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(law);
        ValidateSplineRadiusTolerance(tolerance);
        return TryRoundWithCubicLaw(body, edge, law.BezierSpans, law.MinimumPositive, law.Maximum, out rounded, tolerance);
    }

    private static bool TryRoundWithCubicLaw(Brep body, BrepEdgeId edge, ReadOnlySpan<RadiusBezierSpan> spans,
        double minimumRadius, double maximumRadius, [NotNullWhen(true)] out Brep? rounded, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        rounded = null;
        if (minimumRadius <= tolerance)
            return false;
        var startRadius = spans[0].Law.Start;
        var endRadius = spans[^1].Law.End;
        if (startRadius != 0 && endRadius != 0 && minimumRadius == maximumRadius)
            return TryRoundEdges(body, [edge], minimumRadius, out rounded, tolerance);
        Span<int> masks = stackalloc int[8];
        Span<BrepFaceId> faces = stackalloc BrepFaceId[6];
        try
        {
            if (startRadius == 0 || endRadius == 0)
                return TryRoundPlanarTaper(body, edge, spans, maximumRadius, tolerance, out rounded);
            if (!TryReadRoundBox(body, edge, tolerance, masks, faces, out var frame, out var size) ||
                !(Math.Min(size.X, size.Y) - maximumRadius > tolerance))
                return false;
            if (!TryFitBoxRound(frame, size, spans, tolerance, out var surface, out var firstEnd, out var lastEnd))
                return false;
            return TryFinishRadiusLawBox(body, frame, size, faces, tolerance, startRadius, endRadius,
                surface, firstEnd, lastEnd, out rounded);
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    /// <summary>Fits the envelope of a cubic rolling-ball radius law between two intersecting planes.</summary>
    /// <param name="first">The first plane and the signed starting radius.</param>
    /// <param name="second">The second plane and the signed starting radius of the same magnitude.</param>
    /// <param name="startHint">A point projected onto the sharp edge to place the first ball station.</param>
    /// <param name="endHint">A point projected onto the sharp edge to place the last ball station.</param>
    /// <param name="law">The Bézier radii, starting at the common magnitude of the signed offsets. The final radius may be zero.</param>
    /// <param name="patch">The fitted envelope with exact planar contact rails, on success.</param>
    /// <param name="tolerance">The finite positive model-space envelope tolerance.</param>
    /// <returns>False for invalid geometry, folding sections, or a fit whose bound exceeds the tolerance.</returns>
    /// <exception cref="ArgumentException">A hint is nonfinite, or the starting offsets do not match the law's starting radius.</exception>
    /// <exception cref="ArgumentNullException">A support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A law control radius or the tolerance is invalid.</exception>
    public static bool TryCreateCubicRadiusRound(RollingBallSupport first, RollingBallSupport second, Point3d startHint, Point3d endHint,
        CubicRadiusLaw law, [NotNullWhen(true)] out CubicRadiusRoundPatch? patch, double tolerance = 1e-6)
    {
        ValidateCubicLaw(law, tolerance);
        if (ValidateRoundOffsets(first, second, tolerance) != law.Start)
            throw new ArgumentException("The starting offsets must match the law's starting radius.", nameof(law));
        return TryFitSplineRadiusRound(first, second, startHint, endHint, [new(law)], law.Maximum, out patch, tolerance);
    }

    /// <summary>Fits a rolling-ball envelope between intersecting planes using a cubic B-spline radius law.</summary>
    /// <param name="first">The first plane and its signed starting radius.</param>
    /// <param name="second">The second plane and its signed starting radius of the same magnitude.</param>
    /// <param name="startHint">A point projected onto the sharp edge to place the first ball station.</param>
    /// <param name="endHint">A point projected onto the sharp edge to place the last ball station.</param>
    /// <param name="law">The law mapped to the interval between the projected stations.</param>
    /// <param name="patch">The fitted envelope and its exact piecewise cubic contact rails, on success.</param>
    /// <param name="tolerance">The finite positive model-space envelope tolerance.</param>
    /// <returns>False if the geometry folds or cannot be fitted within tolerance.</returns>
    /// <exception cref="ArgumentNullException">A support or the law is null.</exception>
    /// <exception cref="ArgumentException">A hint is nonfinite or a starting offset does not match the law's starting radius.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public static bool TryCreateSplineRadiusRound(RollingBallSupport first, RollingBallSupport second, Point3d startHint, Point3d endHint,
        CubicBSplineRadiusLaw law, [NotNullWhen(true)] out CubicRadiusRoundPatch? patch, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(law);
        ValidateSplineRadiusTolerance(tolerance);
        if (ValidateRoundOffsets(first, second, tolerance) != law.Start)
            throw new ArgumentException("The starting offsets must match the law's starting radius.", nameof(law));
        return TryFitSplineRadiusRound(first, second, startHint, endHint, law.BezierSpans, law.Maximum, out patch, tolerance);
    }

    private static bool TryFitSplineRadiusRound(RollingBallSupport first, RollingBallSupport second,
        Point3d startHint, Point3d endHint, ReadOnlySpan<RadiusBezierSpan> spans, double maximumRadius,
        [NotNullWhen(true)] out CubicRadiusRoundPatch? patch, double tolerance)
    {
        patch = null;
        if (!TryReadRadiusLawFrame(first, second, startHint, endHint, maximumRadius, tolerance, out var frame))
            return false;
        var fit = new CubicEnvelopeFit(frame.Origin, frame.Axis, frame.FirstRail, frame.SecondRail, frame.Opening, tolerance);
        return fit.TryBuild(spans, frame.Length, out patch);
    }

    private readonly record struct RadiusLawFrame(Point3d Origin, Vector3d Axis, Vector3d FirstRail, Vector3d SecondRail,
        double Opening, double Length);

    private static bool TryReadRadiusLawFrame(RollingBallSupport first, RollingBallSupport second, Point3d startHint,
        Point3d endHint, double maximumRadius, double tolerance, out RadiusLawFrame frame)
    {
        if (!startHint.IsFinite || !endHint.IsFinite)
            throw new ArgumentException("Both station hints must be finite.");
        frame = default;
        if (!TryReadSupport(first, out var a) || !a.IsPlane || !TryReadSupport(second, out var b) || !b.IsPlane ||
            !TryReadSpine(a with { Offset = 0 }, b with { Offset = 0 }, startHint, out var sharp))
            return false;

        var signedLength = endHint.OffsetFrom(startHint).Dot(sharp.Direction);
        var length = Math.Abs(signedLength);
        if (!(length > tolerance && double.IsFinite(length)))
            return false;
        var direction = sharp.Direction.Scale(Math.Sign(signedLength));
        var n0 = a.Direction.Scale(Math.Sign(a.Offset));
        var n1 = b.Direction.Scale(Math.Sign(b.Offset));
        var sum = n0.Add(n1);
        var opening = .5 * sum.LengthSquared;
        if (!(opening > AngularRoundoff && opening < 2))
            return false;
        var inward = sum.Divide(opening);
        var rail0 = inward.Subtract(n0);
        var rail1 = inward.Subtract(n1);
        if (!(RailDeviation(a, rail0) <= tolerance && RailDeviation(b, rail1) <= tolerance))
            return false;
        frame = new(sharp.Origin, direction, rail0, rail1, opening, length);
        return true;

        double RailDeviation(Support plane, Vector3d offsetPerRadius) => Math.Abs(plane.Distance(sharp.Origin)) +
            length * Math.Abs(plane.Direction.Dot(direction)) + maximumRadius * Math.Abs(plane.Direction.Dot(offsetPerRadius));
    }

    private static void ValidateCubicLaw(CubicRadiusLaw law, double tolerance)
    {
        if (!(law.Minimum >= 0 && law.MinimumPositive > 1e-12 && double.IsFinite(law.Maximum)))
            throw new ArgumentOutOfRangeException(nameof(law));
        ValidateSplineRadiusTolerance(tolerance);
    }

    private static void ValidateSplineRadiusTolerance(double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private sealed class CubicEnvelopeFit(Point3d origin, Vector3d axis, Vector3d rail0, Vector3d rail1,
        double opening, double tolerance)
    {
        private const int Degree = 8;
        private const int MaximumDepth = 10;
        private readonly List<Point3d> _points = [];
        private readonly List<double> _weights = [];
        private readonly List<double> _breaks = [];
        private readonly double _shape = (2 - opening) / opening;
        private readonly double _initialWeight = Math.Sqrt(opening / 2);
        private (double Start, double End, CubicRadiusLaw Law) _segment;
        private double _maximumRadius;
        private (double Start, double Middle, double End) _slope;
        private double _errorBound;

        public bool TryBuild(ReadOnlySpan<RadiusBezierSpan> spans, double length, [NotNullWhen(true)] out CubicRadiusRoundPatch? patch)
        {
            patch = null;
            _breaks.Add(spans[0].Start * length);
            for (var i = 0; i < spans.Length; i++)
            {
                var span = spans[i];
                var law = span.Law;
                _segment = new(span.Start * length, span.End * length, law);
                if (!(_segment.End > _segment.Start && law.Minimum >= 0 && law.Maximum > 0 && double.IsFinite(law.Maximum)) ||
                    (law.Start == 0 && i > 0) || (law.End == 0 && i + 1 < spans.Length))
                    return false;
                _maximumRadius = law.Maximum;
                var (initial, middle, final) = span.Derivative;
                if (!double.IsFinite(initial) || !double.IsFinite(middle) || !double.IsFinite(final))
                    return false;
                _slope = (initial / length, middle / length, final / length);
                RoundedInterval[] slope = [(RoundedInterval)initial / length,
                    (RoundedInterval)middle / length, (RoundedInterval)final / length];
                var scale = origin.MaximumMagnitude + Math.Max(length, Math.Max(Math.Abs(_segment.Start), Math.Abs(_segment.End))) +
                    _maximumRadius * (1 + rail0.Length + rail1.Length + _shape * slope.Max(k => k.Magnitude));
                var roundoff = 128 * (Math.BitIncrement(1) - 1) * scale;
                if (!(roundoff < tolerance) || !AddSpan(_segment.Start, _segment.End, slope, roundoff, 0))
                    return false;
            }
            if (_points.Any(point => !point.IsFinite))
                return false;

            var knots = new double[_points.Count / 3 + Degree + 1];
            var position = 0;
            for (var i = 0; i < _breaks.Count; i++)
            {
                var count = i == 0 || i == _breaks.Count - 1 ? Degree + 1 : Degree;
                knots.AsSpan(position, count).Fill(_breaks[i]);
                position += count;
            }
            var surface = new BSplineSurface(Degree, 2, _points.ToArray(), knots, [0, 0, 0, 1, 1, 1], _weights.ToArray());
            patch = new(surface, _errorBound);
            return true;
        }

        private bool AddSpan(double a, double b, RoundedInterval[] slope, double roundoff, int depth)
        {
            var width = b - a;
            var begin = Station(a);
            var end = Station(b);
            double[] weight = [begin.Weight, begin.Weight + width * begin.WeightDerivative / 3,
                end.Weight - width * end.WeightDerivative / 3, end.Weight];
            var fit = BoundFit(weight, slope, width);
            if (fit + roundoff <= tolerance)
            {
                AppendSpan(a, b, begin, end, weight);
                _errorBound = Math.Max(_errorBound, fit + roundoff);
                return true;
            }
            var mid = a + width / 2;
            if (depth == MaximumDepth || a >= mid || mid >= b)
                return false;
            var p = (slope[0] + slope[1]) * .5;
            var q = (slope[1] + slope[2]) * .5;
            var k = (p + q) * .5;
            return AddSpan(a, mid, [slope[0], p, k], roundoff, depth + 1) &&
                   AddSpan(mid, b, [k, q, slope[2]], roundoff, depth + 1);
        }

        private (double Radius, double Slope, double Acceleration, double Weight, double WeightDerivative) Station(double station)
        {
            var width = _segment.End - _segment.Start;
            var law = _segment.Law;
            var t = (station - _segment.Start) / width;
            var s = 1 - t;
            var radius = s * s * (s * law.Start + 3 * t * law.FirstControl) + t * t * (3 * s * law.SecondControl + t * law.End);
            var k = s * s * _slope.Start + 2 * s * t * _slope.Middle + t * t * _slope.End;
            var acceleration = 2 * (s * (_slope.Middle - _slope.Start) + t * (_slope.End - _slope.Middle)) / width;
            var q = 1 + _shape * k * k;
            var weight = _initialWeight / Math.Sqrt(q);
            return (radius, k, acceleration, weight, -weight * (_shape * k) * acceleration / q);
        }

        private double BoundFit(double[] polynomial, RoundedInterval[] slope, double width)
        {
            var pMin = polynomial.Min();
            if (!(pMin > AngularRoundoff))
                return double.PositiveInfinity;
            var k = slope.Max(value => value.Magnitude);
            var a = (new RoundedInterval(2, 2) * (slope[1] - slope[0]) / width).Magnitude;
            var b = (new RoundedInterval(2, 2) * (slope[2] - slope[1]) / width).Magnitude;
            var acceleration = Math.Max(a, b);
            var weightRate = 3 * Math.Max(Math.Abs(polynomial[1] - polynomial[0]),
                Math.Max(Math.Abs(polynomial[2] - polynomial[1]), Math.Abs(polynomial[3] - polynomial[2]))) / width;
            var upper = Math.Max(polynomial.Max(), _initialWeight);
            var delta = _shape * _maximumRadius * k;
            var deltaRate = _shape * (k * k + _maximumRadius * acceleration);
            // The axial coordinate is s + alpha(s,v) delta(s), where alpha is the middle
            // weight's share of the section. Bound both the exact and the fitted derivatives.
            if (!(deltaRate * upper / (1 + upper) + .25 * delta * Math.Max(weightRate / pMin, _shape * k * acceleration) < 1 - 1e-10))
                return double.PositiveInfinity;

            var q = EncloseProduct(slope, slope);
            for (var i = 0; i < q.Length; i++)
                q[i] = 1 + _shape * q[i];
            var w = Array.ConvertAll(polynomial, value => new RoundedInterval(value, value));
            var residual = EncloseProduct(q, EncloseProduct(w, w));
            var qMax = (1 + (RoundedInterval)_shape * k * k).High;
            var wMin = Math.BitDecrement(_initialWeight / Math.BitIncrement(Math.Sqrt(qMax)));
            var bound = residual.Max(value => (value - opening / 2).Magnitude);
            var distance = Math.BitIncrement(_maximumRadius * Math.Sqrt(_shape * qMax));
            // |w - p| = |Q p² - w0²| / (Q (w + p)). The derivative of the middle
            // weight's share with respect to log(w) is at most one quarter.
            return Math.BitIncrement((distance * bound) / (4 * (wMin + pMin) * Math.Min(wMin, pMin)));
        }

        private void AppendSpan(double a, double b,
            (double Radius, double Slope, double Acceleration, double Weight, double WeightDerivative) begin,
            (double Radius, double Slope, double Acceleration, double Weight, double WeightDerivative) end, double[] weight)
        {
            var width = b - a;
            ReadOnlySpan<double> radius = [begin.Radius, begin.Radius + width * begin.Slope / 3, end.Radius - width * end.Slope / 3, end.Radius];
            ReadOnlySpan<double> slope = [begin.Slope, begin.Slope + width * begin.Acceleration / 2, end.Slope];
            var middle = Product(radius, slope);
            for (var i = 0; i < middle.Length; i++)
                middle[i] = a + width * (i / 5d) + _shape * middle[i];
            var weighted = Product(weight, middle);
            ReadOnlySpan<double> ones = [1, 1, 1, 1, 1, 1];
            var elevatedWeights = Product(weight, ones);
            var elevatedRadii = Product(radius, ones);
            for (var i = _points.Count == 0 ? 0 : 1; i <= Degree; i++)
            {
                var sharp = origin.Along(axis, a + width * (i / (double)Degree));
                _points.Add(sharp.Along(rail0, elevatedRadii[i]));
                var collapsed = (i == 0 && begin.Radius == 0) || (i == Degree && end.Radius == 0);
                _points.Add(collapsed ? sharp : origin.Along(axis, weighted[i] / elevatedWeights[i]));
                _points.Add(sharp.Along(rail1, elevatedRadii[i]));
                _weights.Add(1);
                _weights.Add(elevatedWeights[i]);
                _weights.Add(1);
            }
            _breaks.Add(b);
        }

        private static double[] Product(ReadOnlySpan<double> left, ReadOnlySpan<double> right)
        {
            var values = new double[left.Length + right.Length - 1];
            Span<double> factors = stackalloc double[left.Length];
            for (var i = 0; i < values.Length; i++)
            {
                var first = SplineControlNet.FillProductWeights(left.Length - 1, right.Length - 1, i, factors, out var count);
                for (var j = 0; j < count; j++)
                    values[i] += factors[j] * left[first + j] * right[i - first - j];
            }
            return values;
        }

        internal static RoundedInterval[] EncloseProduct(ReadOnlySpan<RoundedInterval> left, ReadOnlySpan<RoundedInterval> right) =>
            RoundedBernstein.Product(left, right);
    }
}
