// Adapts the touch sections and spline radius continuation in SolidCore's blend module. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A fitted rolling-ball envelope with a spline radius law.</summary>
public sealed class RadiusLawRoundPatch
{
    internal RadiusLawRoundPatch(BSplineSurface surface, double errorBound)
    {
        Surface = surface;
        EnvelopeErrorBound = errorBound;
    }

    /// <summary>Gets the fitted surface. U is the ball station and V runs between the contact rails.</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the model-space bound on the envelope fit, including the control net roundoff.</summary>
    public double EnvelopeErrorBound { get; }

    /// <summary>Creates an open sheet ending at the first and last touch sections or a zero-radius tip.</summary>
    public Brep ToBrep() => BrepPrimitives.CreateRoundEnvelopeSheet(Surface, null);
}

public static partial class ExactRoundBuilder
{
    /// <summary>Fits a rolling-ball envelope between intersecting planes using a polynomial or rational spline law.</summary>
    /// <param name="first">The first plane and its signed starting radius.</param>
    /// <param name="second">The second plane and its signed starting radius of the same magnitude.</param>
    /// <param name="startHint">A point projected onto the sharp edge to place the first station.</param>
    /// <param name="endHint">A point projected onto the sharp edge to place the last station.</param>
    /// <param name="law">The radius law mapped over the projected interval. One final radius may equal zero.</param>
    /// <param name="patch">The fitted patch with its planar contact rails, on success.</param>
    /// <param name="tolerance">The finite positive model-space envelope tolerance.</param>
    /// <returns>False for a slope discontinuity, folding geometry, or a fit outside the given tolerance.</returns>
    /// <exception cref="ArgumentNullException">A support or the law is null.</exception>
    /// <exception cref="ArgumentException">A hint is nonfinite or a starting offset differs from the law's starting radius.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public static bool TryCreateRadiusLawRound(RollingBallSupport first, RollingBallSupport second, Point3d startHint,
        Point3d endHint, SplineRadiusLaw law, [NotNullWhen(true)] out RadiusLawRoundPatch? patch, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(law);
        if (ValidateRoundOffsets(first, second, tolerance) != law.Start)
            throw new ArgumentException("The starting offsets must match the law's starting radius.", nameof(law));
        patch = null;
        if (!TryReadRadiusLawFrame(first, second, startHint, endHint, law.Maximum, tolerance, out var frame) ||
            !law.CornerFractions.IsEmpty)
            return false;
        try
        {
            return new RadiusLawEnvelopeFit(frame, tolerance).TryBuild(law.ProjectiveCurve, out patch);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Rounds a straight edge using a polynomial or rational spline radius law.</summary>
    /// <param name="body">A rectangular solid, a box with one cylindrical corner round, or a planar solid with a supported taper end.</param>
    /// <param name="edge">The edge ID in the input snapshot.</param>
    /// <param name="law">The radius law in edge start-to-end order.</param>
    /// <param name="rounded">The closed solid with the trimmed support and blend faces, on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the box, envelope, and end trims.</param>
    /// <returns>False if the selected support or law is unsupported or the round cannot be fitted and trimmed at the given tolerance.</returns>
    /// <remarks>Dips use spherical zones and peaks use a shared intersection edge between adjacent envelopes.
    /// A continuous-slope law may close at either or both endpoints on a planar solid. A positive endpoint requires a perpendicular cap at a three-edge corner.
    /// Laws with interior slope changes support zero endpoints on rectangular solids.
    /// At an existing cylindrical corner round, a single linear span with positive endpoint radii can continue to the cylinder.</remarks>
    /// <exception cref="ArgumentNullException">The body or law is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or tolerance is invalid.</exception>
    public static bool TryRoundEdgeWithRadiusLaw(Brep body, BrepEdgeId edge, SplineRadiusLaw law,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(law);
        ValidateSplineRadiusTolerance(tolerance);
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        rounded = null;
        if (law.MinimumPositive <= tolerance)
            return false;
        var tapers = law.Start == 0 || law.End == 0;
        if (!tapers && law.MinimumPositive == law.Maximum)
            return TryRoundEdges(body, [edge], law.MinimumPositive, out rounded, tolerance) ||
                TryRoundConstantLawOverTaperedWedge(body, edge, law.MinimumPositive, tolerance, out rounded);

        Span<int> masks = stackalloc int[8];
        Span<BrepFaceId> faces = stackalloc BrepFaceId[6];
        try
        {
            if (!tapers && body.Faces.Length == 7 && law.ProjectiveCurve.Degree == 1 &&
                law.ProjectiveCurve.ControlPoints is [var first, var last] && first.Y == last.Y)
                return TryRoundAtCylinder(body, new(edge, law.Start, law.End), tolerance, out rounded);
            if (tapers && law.CornerFractions.IsEmpty)
                return TryRoundPlanarTaper(body, edge, law, tolerance, out rounded);
            if (!law.CornerFractions.IsEmpty && law.ReadLinearStations() is { } stations)
                return TryRoundEdgeWithRadiusStations(body, edge, stations, out rounded, tolerance);
            if (!TryReadRoundBox(body, edge, tolerance, masks, faces, out var frame, out var size) ||
                !(Math.Min(size.X, size.Y) - law.Maximum > tolerance))
                return false;
            if (!law.CornerFractions.IsEmpty)
                return TryFitCorneredRadiusLaw(frame, size, law, tolerance, out var chain) &&
                    TryFinishRadiusChain(body, frame, size, faces, law.Start, law.End, chain, tolerance, out rounded);
            var startRate = law.EvaluateWithDerivative(0).Derivative;
            var endRate = law.EvaluateWithDerivative(1).Derivative;
            var fitTolerance = BoxRoundFitTolerance(frame, size, startRate != 0 || endRate != 0, tolerance);
            if (!(fitTolerance > 0))
                return false;
            var curve = law.ProjectiveCurve;
            if (startRate > 0 && !TryExtendRadiusLaw(curve, 0, law.Start, startRate, size.Z, fitTolerance, out curve))
                return false;
            if (endRate < 0 && !TryExtendRadiusLaw(curve, 1, law.End, endRate, size.Z, fitTolerance, out curve))
                return false;
            var local = new RadiusLawFrame(default, new(0, 0, 1), new(0, 1, 0), new(1, 0, 0), 1, size.Z);
            if (!new RadiusLawEnvelopeFit(local, fitTolerance).TryBuild(curve, out var patch, Math.Min(size.X, size.Y) - tolerance) ||
                !TryTrimRadiusLawBox(frame, patch.Surface, size.Z, startRate, endRate, fitTolerance,
                    out var surface, out var firstEnd, out var lastEnd))
                return false;
            return TryFinishRadiusLawBox(body, frame, size, faces, tolerance, law.Start, law.End, surface, firstEnd, lastEnd, out rounded);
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

    private static bool TryRoundPlanarTaper(Brep body, BrepEdgeId edge, SplineRadiusLaw law, double tolerance,
        [NotNullWhen(true)] out Brep? rounded)
    {
        var bothTips = law.Start == 0 && law.End == 0;
        var reversed = law.Start == 0 && !bothTips;
        var wideRate = bothTips ? 0 : reversed ? -law.EvaluateWithDerivative(1).Derivative : law.EvaluateWithDerivative(0).Derivative;
        var wideRadius = reversed ? law.End : law.Start;
        return TryRoundPlanarTaper(body, edge, reversed, bothTips, wideRate, law.Maximum, tolerance, Fit, out rounded);

        BSplineSurface? Fit(RadiusLawFrame frame, double fitTolerance)
        {
            var curve = reversed ? law.ProjectiveCurve.Reverse() : law.ProjectiveCurve;
            if (wideRate > 0 && !TryExtendRadiusLaw(curve, 0, wideRadius, wideRate, frame.Length, fitTolerance,
                    out curve, frame.Opening))
                return null;
            return new RadiusLawEnvelopeFit(frame, fitTolerance).TryBuild(curve, out var patch) ? patch.Surface : null;
        }
    }

    private static bool TryExtendRadiusLaw(BSplineCurve original, double at, double radius, double velocity, double length,
        double tolerance, [NotNullWhen(true)] out BSplineCurve? extended, double opening = 1)
    {
        var direction = at == 0 ? -1 : 1;
        var shift = -direction * RoundCapAxialShift(radius, velocity / length, opening);
        extended = original;
        if (shift <= tolerance / 4)
            return true;

        var step = shift / length;
        for (var attempt = 0; attempt < 12; attempt++, step *= 2)
        {
            var outside = at + direction * step;
            if (!double.IsFinite(outside) || outside == at)
                return false;
            var candidate = original.ExtendToParameter(outside);
            var (value, derivative) = candidate.EvaluateWithDerivative(outside);
            if (!(value.X > 0 && value.Y > 0))
                return false;
            var r = value.X / value.Y;
            var k = ((derivative.X - r * derivative.Y) / value.Y) / length;
            if (direction * ((outside - at) * length + RoundCapAxialShift(r, k, opening)) >= 0)
            {
                extended = candidate;
                return true;
            }
        }
        return false;
    }

    private sealed class RadiusLawEnvelopeFit(RadiusLawFrame frame, double tolerance)
    {
        private readonly List<Point3d> _points = [];
        private readonly List<double> _weights = [];
        private readonly List<double> _knots = [];
        private readonly double _shape = (2 - frame.Opening) / frame.Opening;
        private readonly double _weightScale = Math.Sqrt(frame.Opening / 2);
        private int _degree;
        private double _error;

        public bool TryBuild(BSplineCurve curve, [NotNullWhen(true)] out RadiusLawRoundPatch? patch,
            double clearance = double.PositiveInfinity)
        {
            patch = null;
            _degree = checked(3 * curve.Degree + 4);
            var knots = curve.Knots;
            var degree = curve.Degree;
            var first = curve.DomainStart;
            for (var i = degree + 1; i < curve.ControlPoints.Length;)
            {
                var begin = i++;
                var knot = knots[begin];
                while (knots[i] == knot)
                    i++;
                if (i - begin != degree)
                    continue;
                if (!AppendLaw(curve.Extract(new(first, knot)), clearance, first == curve.DomainStart, false))
                    return false;
                first = knot;
            }
            if (!AppendLaw(first == curve.DomainStart ? curve : curve.Extract(new(first, curve.DomainEnd)),
                    clearance, first == curve.DomainStart, true))
                return false;
            var surface = new BSplineSurface(_degree, 2, _points.ToArray(), _knots.ToArray(), [0, 0, 0, 1, 1, 1], _weights.ToArray());
            patch = new(surface, _error);
            return true;
        }

        private bool AppendLaw(BSplineCurve curve, double clearance, bool firstPiece, bool lastPiece)
        {
            var (radius, rate, second) = RefineRadius(curve);
            var degree = radius.Degree;
            var knots = radius.Knots;
            for (var span = degree; span < radius.ControlPoints.Length; span += degree)
            {
                var a = knots[span] * frame.Length;
                var b = knots[span + 1] * frame.Length;
                if (!(double.IsFinite(a) && double.IsFinite(b) && a < b))
                    return false;
                var points = radius.ControlPoints.Slice(span - degree, degree + 1).ToArray();
                var index = (span - degree) / degree;
                var velocity = rate.AsSpan(index * (degree - 1), degree);
                var numerator = Array.ConvertAll(points, p => (RoundedInterval)p.X);
                var denominator = Array.ConvertAll(points, p => (RoundedInterval)p.Y);
                for (var i = 0; i <= degree; i++)
                {
                    var atTip = (firstPiece && span == degree && i == 0) ||
                        (lastPiece && span + 1 == radius.ControlPoints.Length && i == degree);
                    if (!(denominator[i].Low > 0) || !(numerator[i].Low > 0 || (atTip && numerator[i] == default)) ||
                        !((numerator[i] / denominator[i]).High < clearance))
                        return false;
                }
                var dn = new RoundedInterval[degree];
                var dd = new RoundedInterval[degree];
                for (var i = 0; i < degree; i++)
                {
                    dn[i] = (RoundedInterval)velocity[i].X / frame.Length;
                    dd[i] = (RoundedInterval)velocity[i].Y / frame.Length;
                }
                var slope = Sum(Product(dn, denominator), Product(numerator, dd), -1);
                RoundedInterval[] slopeDerivative = [0];
                if (degree > 1)
                {
                    var d2n = new RoundedInterval[degree - 1];
                    var d2d = new RoundedInterval[degree - 1];
                    for (var i = 0; i < degree - 1; i++)
                    {
                        var change = second[index * (degree - 1) + i];
                        d2n[i] = (RoundedInterval)change.X / frame.Length / frame.Length;
                        d2d[i] = (RoundedInterval)change.Y / frame.Length / frame.Length;
                    }
                    slopeDerivative = Sum(Product(d2n, denominator), Product(numerator, d2d), -1);
                }
                var acceleration = Sum(Product(slopeDerivative, denominator), Product(slope, dd), -2);
                if (!AddSpan(a, b, new(numerator, denominator, slope, acceleration), 0))
                    return false;
            }
            return true;
        }

        private static (BSplineCurve Radius, Point3d[] Rate, Point3d[] Second) RefineRadius(BSplineCurve curve)
        {
            var degree = curve.Degree;
            var knots = curve.Knots;
            var controls = curve.ControlPoints;
            var radiusKnots = new List<double>();
            var rateKnots = new List<double>();
            var secondKnots = new List<double>();
            for (var i = degree + 1; i < controls.Length;)
            {
                var start = i++;
                while (knots[i] == knots[start])
                    i++;
                for (var multiplicity = i - start; multiplicity < degree; multiplicity++)
                {
                    radiusKnots.Add(knots[start]);
                    if (multiplicity < degree - 1)
                        rateKnots.Add(knots[start]);
                    if (multiplicity < degree - 2)
                        secondKnots.Add(knots[start]);
                }
            }
            // Form the derivative control net before refining. Nearby knots need not
            // turn roundoff in almost equal refined controls into apparent velocity.
            var derivative = DifferentiateControlNet(controls, knots, degree);
            Point3d[] second = [];
            if (degree > 1)
            {
                second = DifferentiateControlNet(derivative, knots[1..^1], degree - 1);
                derivative = new BSplineCurve(degree - 1, derivative, knots[1..^1]).InsertKnots(rateKnots.ToArray()).ControlPoints.ToArray();
                if (degree > 2)
                {
                    var refined = BSplineCurve.FromControlNet(degree - 2, second, knots[2..^2]).InsertKnots(secondKnots.ToArray());
                    var pieces = new List<Point3d>();
                    var refinedKnots = refined.Knots;
                    for (var i = refined.Degree; i < refined.ControlPoints.Length; i++)
                        if (refinedKnots[i] < refinedKnots[i + 1])
                            pieces.AddRange(refined.ControlPoints.Slice(i - refined.Degree, refined.Degree + 1));
                    second = pieces.ToArray();
                }
            }
            return (curve.InsertKnots(radiusKnots.ToArray()), derivative, second);

            static Point3d[] DifferentiateControlNet(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> knots, int degree)
            {
                var derived = new Point3d[points.Length - 1];
                for (var i = 0; i < derived.Length; i++)
                {
                    var delta = points[i + 1].OffsetFrom(points[i]);
                    var width = knots[i + degree + 1] - knots[i + 1];
                    derived[i] = delta.Divide(width).Scale(degree).AsPoint();
                    if (!derived[i].IsFinite)
                        throw new ArithmeticException("The radius law derivative exceeds double precision.");
                }
                return derived;
            }
        }

        private bool AddSpan(double a, double b, RadiusCell cell, int depth)
        {
            var width = b - a;
            var (first, firstRate) = SectionWeight(cell, 0);
            var (last, lastRate) = SectionWeight(cell, ^1);
            double[] weight = [first, first + width * firstRate / 3, last - width * lastRate / 3, last];
            var bound = BoundFit(cell, weight, width);
            if (bound < tolerance && TryAppend(a, b, cell, weight, bound))
                return true;
            var mid = a + width / 2;
            if (depth == 10 || !(a < mid && mid < b))
                return false;
            var (left, right) = cell.Split((mid - a) / width);
            return AddSpan(a, mid, left, depth + 1) && AddSpan(mid, b, right, depth + 1);
        }

        private (double Weight, double Rate) SectionWeight(RadiusCell cell, Index index)
        {
            var den = Center(cell.Denominator[index]);
            var k = Center(cell.Slope[index]) / den / den;
            var accel = Center(cell.Acceleration[index]) / den / den / den;
            var q = 1 + _shape * k * k;
            var weight = _weightScale / Math.Sqrt(q);
            return (weight, -weight * _shape * k * accel / q);
        }

        private double BoundFit(RadiusCell cell, double[] weight, double width)
        {
            var pMin = weight.Min();
            var dMin = cell.Denominator.Min(d => d.Low);
            if (!(pMin > AngularRoundoff && dMin > 0))
                return double.PositiveInfinity;

            var den = (RoundedInterval)dMin;
            var den2 = den * den;
            var den3 = den2 * den;
            var k = ((RoundedInterval)MaxMagnitude(cell.Slope) / den2).High;
            var accel = ((RoundedInterval)MaxMagnitude(cell.Acceleration) / den3).High;
            var radius = 0d;
            for (var i = 0; i < cell.Numerator.Length; i++)
                radius = Math.Max(radius, (cell.Numerator[i] / cell.Denominator[i]).High);
            var polynomial = Array.ConvertAll(weight, value => (RoundedInterval)value);
            var weightRate = MaxMagnitude(Differentiate(polynomial, width));
            var upper = Math.Max(weight.Max(), _weightScale);
            var delta = _shape * radius * k;
            var deltaRate = _shape * (k * k + radius * accel);
            if (!(deltaRate * upper / (1 + upper) + .25 * delta * Math.Max(weightRate / pMin, _shape * k * accel) < 1 - 1e-10))
                return double.PositiveInfinity;

            // Clear denominator D^4 in (1 + A k²) p² - w0² before bounding the residual.
            var square = Product(cell.Denominator, cell.Denominator);
            var fourth = Product(square, square);
            var q = Sum(fourth.ToArray(), Elevate(Product(cell.Slope, cell.Slope), 2), _shape);
            var residual = Sum(Product(q, Product(polynomial, polynomial)), Elevate(fourth, 6), -frame.Opening / 2);
            var maxResidual = ((RoundedInterval)MaxMagnitude(residual) / (den3 * den)).High;
            var qMax = (1 + (RoundedInterval)_shape * k * k).High;
            var wMin = Math.BitDecrement(_weightScale / Math.BitIncrement(Math.Sqrt(qMax)));
            var distance = Math.BitIncrement(radius * Math.Sqrt(_shape * qMax));
            return Math.BitIncrement(distance * maxResidual / (4 * (wMin + pMin) * Math.Min(wMin, pMin)));
        }

        private bool TryAppend(double a, double b, RadiusCell cell, double[] weight, double error)
        {
            var d2 = Product(cell.Denominator, cell.Denominator);
            var d3 = Product(d2, cell.Denominator);
            var railAxial = Product(d3, new RoundedInterval[] { a, b });
            var middleAxial = Sum(railAxial.ToArray(), Elevate(Product(cell.Numerator, cell.Slope), 2), _shape);
            var p = Array.ConvertAll(weight, value => (RoundedInterval)value);
            var railWeight = Elevate(d3, 4);
            var middleWeight = Elevate(Product(d3, p), 1);
            var railRadius = Elevate(Product(cell.Numerator, d2), 4);
            railAxial = Elevate(railAxial, 3);
            middleAxial = Product(middleAxial, p);

            var points = new Point3d[3 * (_degree + 1)];
            var weights = new double[points.Length];
            var minimumWeight = double.PositiveInfinity;
            var scale = frame.Origin.MaximumMagnitude;
            var controlError = 0d;
            var weightError = 0d;
            for (var i = 0; i <= _degree; i++)
            {
                double? tip = i == 0 && cell.Numerator[0] == default ? a :
                    i == _degree && cell.Numerator[^1] == default ? b : null;
                if (!AddControl(3 * i, railWeight[i], railAxial[i], railRadius[i], frame.FirstRail, tip) ||
                    !AddControl(3 * i + 1, middleWeight[i], middleAxial[i], 0, default, tip) ||
                    !AddControl(3 * i + 2, railWeight[i], railAxial[i], railRadius[i], frame.SecondRail, tip))
                    return false;
            }
            var roundoff = (controlError + weightError * scale) / minimumWeight
                + 256 * (Math.BitIncrement(1) - 1) * scale;
            var skip = _points.Count == 0 ? 0 : 3;
            for (var i = 0; i < skip; i++)
            {
                var index = _points.Count - 3 + i;
                var pointShift = points[i].OffsetFrom(_points[index]).Length;
                var weightRatio = Math.Abs(weights[i] - _weights[index]) / Math.Min(minimumWeight, _weights[index]);
                roundoff += pointShift + 2 * scale * weightRatio;
            }
            if (!(error + roundoff <= tolerance))
                return false;
            _error = Math.Max(_error, error + roundoff);
            if (skip == 0)
                _knots.AddRange(Enumerable.Repeat(a, _degree + 1));
            else
                _knots.RemoveAt(_knots.Count - 1);
            _knots.AddRange(Enumerable.Repeat(b, _degree + 1));
            _points.AddRange(points.AsSpan(skip));
            _weights.AddRange(weights.AsSpan(skip));
            return true;

            bool AddControl(int index, RoundedInterval w, RoundedInterval z, RoundedInterval r, Vector3d rail, double? tip)
            {
                if (!(w.Low > 0 && double.IsFinite(w.High)))
                    return false;
                var actualWeight = Center(w);
                var s = tip ?? Center(z) / actualWeight;
                var radial = tip.HasValue ? 0 : Center(r) / actualWeight;
                var point = frame.Origin.Along(frame.Axis, s).Along(rail, radial);
                if (!point.IsFinite)
                    return false;
                points[index] = point;
                weights[index] = actualWeight;
                scale = Math.Max(scale, frame.Origin.MaximumMagnitude + (z / w).Magnitude + rail.Length * (r / w).Magnitude);
                minimumWeight = Math.Min(minimumWeight, actualWeight);
                controlError = Math.Max(controlError,
                    (z - (RoundedInterval)actualWeight * s).Magnitude + rail.Length * (r - (RoundedInterval)actualWeight * radial).Magnitude);
                weightError = Math.Max(weightError, (w - actualWeight).Magnitude);
                return true;
            }
        }

        private static double Center(RoundedInterval interval) => interval.Low + (interval.High - interval.Low) / 2;

        private static double MaxMagnitude(RoundedInterval[] polynomial) => polynomial.Max(value => value.Magnitude);

        private static RoundedInterval[] Differentiate(RoundedInterval[] polynomial, double width)
        {
            var degree = polynomial.Length - 1;
            var velocity = new RoundedInterval[degree];
            var scale = (RoundedInterval)degree / width;
            for (var i = 0; i < degree; i++)
                velocity[i] = (polynomial[i + 1] - polynomial[i]) * scale;
            return velocity;
        }

        private static RoundedInterval[] Product(ReadOnlySpan<RoundedInterval> a, ReadOnlySpan<RoundedInterval> b) =>
            CubicEnvelopeFit.EncloseProduct(a, b);

        private static RoundedInterval[] Elevate(RoundedInterval[] controls, int levels)
        {
            var ones = new RoundedInterval[levels + 1];
            ones.AsSpan().Fill(1);
            return Product(controls, ones);
        }

        private static RoundedInterval[] Sum(RoundedInterval[] a, RoundedInterval[] b, double multiplier)
        {
            for (var i = 0; i < a.Length; i++)
                a[i] += multiplier * b[i];
            return a;
        }

        private sealed record RadiusCell(RoundedInterval[] Numerator, RoundedInterval[] Denominator,
            RoundedInterval[] Slope, RoundedInterval[] Acceleration)
        {
            public (RadiusCell Left, RadiusCell Right) Split(double fraction)
            {
                var (n0, n1) = SplitPolynomial(Numerator, fraction);
                var (d0, d1) = SplitPolynomial(Denominator, fraction);
                var (s0, s1) = SplitPolynomial(Slope, fraction);
                var (a0, a1) = SplitPolynomial(Acceleration, fraction);
                return (new(n0, d0, s0, a0), new(n1, d1, s1, a1));
            }

            private static (RoundedInterval[] Left, RoundedInterval[] Right) SplitPolynomial(RoundedInterval[] controls, double fraction)
            {
                var work = controls.ToArray();
                var left = new RoundedInterval[work.Length];
                var right = new RoundedInterval[work.Length];
                left[0] = work[0];
                right[^1] = work[^1];
                var complement = 1 - (RoundedInterval)fraction;
                var count = work.Length - 1;
                for (var level = 1; level <= count; level++)
                {
                    for (var i = 0; i <= count - level; i++)
                        work[i] = complement * work[i] + fraction * work[i + 1];
                    left[level] = work[0];
                    right[count - level] = work[count - level];
                }
                return (left, right);
            }
        }
    }
}
