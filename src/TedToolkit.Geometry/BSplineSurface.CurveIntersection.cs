// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the curve/surface hit and overlap conventions in SmApiIntersectCurveSurface, USD BRep v1.0.2.

using System.Numerics;

namespace TedToolkit.Geometry;

/// <summary>A single curve/surface contact with the corresponding source parameters.</summary>
/// <param name="CurveParameter">The parameter on the input curve.</param>
/// <param name="CurveSide">The curve limit at a knot.</param>
/// <param name="SurfaceParameters">The coordinates on the input surface.</param>
/// <param name="CurvePoint">The point on the input curve.</param>
/// <param name="SurfacePoint">The corresponding point on the input surface.</param>
/// <param name="SurfaceUSide">The U limit at a surface knot.</param>
/// <param name="SurfaceVSide">The V limit at a surface knot.</param>
public readonly record struct CurveSurfacePointIntersection(double CurveParameter, SplineKnotSide CurveSide,
    Point2d SurfaceParameters, Point3d CurvePoint, Point3d SurfacePoint, SplineKnotSide SurfaceUSide, SplineKnotSide SurfaceVSide)
{
    /// <summary>Gets the spatial distance between the reported positions.</summary>
    public double Distance => SurfacePoint.OffsetFrom(CurvePoint).Length;
}

/// <summary>A continuous common trace over a positive-length curve interval.</summary>
/// <param name="SourceCurve">The original spatial curve.</param>
/// <param name="Trace">The UV correspondence on the surface, in the original curve parameterization.</param>
public readonly record struct CurveSurfaceOverlap(ICurve3d SourceCurve, CurveOnSurface Trace)
{
    /// <summary>Gets the covered interval on the source curve.</summary>
    public ParameterInterval CurveParameters => new(Trace.DomainStart, Trace.DomainEnd);
}

/// <summary>A finite line interval with a certified same-parameter trace within the search tolerance.</summary>
/// <param name="SourceLine">The supporting line in the input line or segment's parameterization.</param>
/// <param name="Trace">The surface trace in the same parameterization, restricted to the reported interval.</param>
/// <param name="GapUpperBound">The upper bound on pointwise model-space distance over the entire interval.</param>
public readonly record struct CurveSurfaceToleranceContactRange(Line3d SourceLine, CurveOnSurface Trace, double GapUpperBound)
{
    /// <summary>Gets the closed interval on the original line.</summary>
    public ParameterInterval CurveParameters => new(Trace.DomainStart, Trace.DomainEnd);
}

/// <summary>Isolated contacts and continuous traces from a bounded curve/surface search.</summary>
public sealed class CurveSurfaceIntersectionResult
{
    private readonly CurveSurfacePointIntersection[] _points;
    private readonly CurveSurfaceOverlap[] _overlaps;
    private readonly CurveSurfaceToleranceContactRange[] _toleranceContactRanges;

    internal CurveSurfaceIntersectionResult(CurveSurfacePointIntersection[] points, CurveSurfaceOverlap[] overlaps,
        CurveSurfaceToleranceContactRange[]? toleranceContactRanges = null)
    {
        _points = points;
        _overlaps = overlaps;
        _toleranceContactRanges = toleranceContactRanges ?? [];
    }

    /// <summary>Gets isolated contacts ordered by the source curve parameter.</summary>
    public ReadOnlySpan<CurveSurfacePointIntersection> Points => _points;

    /// <summary>Gets the continuous overlap traces in source parameter order.</summary>
    public ReadOnlySpan<CurveSurfaceOverlap> Overlaps => _overlaps;

    /// <summary>Gets the certified tolerance-contact ranges in source parameter order.</summary>
    /// <remarks>A spline-surface search can report a range between two transverse line crossings.
    /// A face query clips the range to the face. Each returned interval has a whole-interval bound for its paired UV trace.
    /// Isolated contacts continue to appear in <see cref="Points"/>.</remarks>
    public ReadOnlySpan<CurveSurfaceToleranceContactRange> ToleranceContactRanges => _toleranceContactRanges;
}

public sealed partial class BSplineSurface
{
    /// <summary>Finds isolated contacts and continuous overlaps with a curve.</summary>
    /// <param name="curve">A B-spline, line, segment, UV curve on this surface, or supported circle.</param>
    /// <param name="tolerance">A nonnegative finite model-space distance tolerance.</param>
    /// <param name="curveDomain">The closed curve range to search. An infinite line requires a finite range.</param>
    /// <param name="surfaceDomain">The positive-area UV rectangle to search, or the active surface domain.</param>
    /// <returns>Contacts with source parameters, continuous overlaps, and any certified line tolerance-contact range.</returns>
    /// <remarks>Distinct source parameters are retained when they evaluate to the same point.
    /// Positive-radius circles support isolated contacts on an unweighted affine bilinear patch with a
    /// nonparallel plane. The circle parameters are radians, including both ends of its natural seam.
    /// A contact-free search returns empty point and overlap spans.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The curve range, UV rectangle, or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve type or composed chart is unsupported.</exception>
    /// <exception cref="ArithmeticException">The search exceeds the available precision or subdivision budget.</exception>
    public CurveSurfaceIntersectionResult IntersectCurve(ICurve3d curve, double tolerance = .001,
        ParameterInterval? curveDomain = null, Bounds2d? surfaceDomain = null) =>
        FindCurveContacts(curve, tolerance, curveDomain, surfaceDomain, includePoints: true, CancellationToken.None,
            includeToleranceContactRanges: true);

    internal CurveSurfaceIntersectionResult FindCurveContacts(ICurve3d curve, double tolerance, ParameterInterval? curveDomain,
        Bounds2d? surfaceDomain, bool includePoints, CancellationToken cancellationToken, bool includeToleranceContactRanges = false)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var range = ResolveIntersectionCurveDomain(curve, tolerance, curveDomain);
        var bounds = ValidateActiveDomain(surfaceDomain, nameof(surfaceDomain));
        if (!(bounds.Width > 0 && bounds.Height > 0 && double.IsFinite(bounds.Width) && double.IsFinite(bounds.Height)))
            throw new ArgumentOutOfRangeException(nameof(surfaceDomain));
        if (range.Length == 0)
        {
            if (!includePoints)
                return new([], []);
            var side = range.Min == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            var point = curve.Evaluate(range.Min, side);
            return TryDropPoint(point, out var drop, bounds, SurfacePointDropMode.OnSurface, tolerance)
                ? new([MakeSurfaceContact(range.Min, side, point, drop.Parameters, drop.Point, bounds)], [])
                : new([], []);
        }

        if (curve is CurveOnSurface trace && ReferenceEquals(trace.Surface, this) &&
            trace.ParameterCurve.ControlPoints.ToArray().All(point => trace.SurfaceDomain.Contains(new(point.X, point.Y))))
        {
            List<CurveSurfacePointIntersection>? points = includePoints ? [] : null;
            var overlaps = new List<CurveSurfaceOverlap>();
            AppendUvContacts(curve, trace.ParameterCurve.Extract(range), bounds, tolerance, points, overlaps);
            return new(points?.ToArray() ?? [], overlaps.ToArray());
        }

        if (includePoints && curve is Circle3d circle)
        {
            if (!(circle.Radius > 0) || !HasExactAffineCircleChart() || !AffineSurfaceChart.TryCreate(this, out var circleChart))
                throw new NotSupportedException("Circle intersections require a positive radius and an affine bilinear chart.");
            return IntersectAffineCircle(circle, range, bounds, tolerance, circleChart);
        }

        var spline = curve switch
        {
            BSplineCurve source => source,
            HomogeneousBSplineCurve homogeneous when !includePoints && homogeneous.TryToBSplineCurve(out var cartesian) => cartesian,
            Polyline3d polyline when !includePoints => polyline.ToBSplineCurve(),
            LineSegment3d line => line.ToBSplineCurve(),
            Line3d => new BSplineCurve(1, [curve.Evaluate(range.Min), curve.Evaluate(range.Max)],
                [range.Min, range.Min, range.Max, range.Max]),
            _ => throw new NotSupportedException("Use a B-spline, a bounded line, or a UV curve on the queried surface."),
        };
        return AffineSurfaceChart.TryCreate(this, out var chart)
            ? IntersectAffineCurve(curve, spline, range, bounds, tolerance, chart, includePoints, cancellationToken)
            : new CurveSurfaceSearch(this, curve, spline, range, bounds, tolerance, includePoints, cancellationToken,
                includeToleranceContactRanges).Run();
    }

    internal static ParameterInterval ResolveIntersectionCurveDomain(ICurve3d curve, double tolerance, ParameterInterval? curveDomain)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (curveDomain is null && (!double.IsFinite(curve.DomainStart) || !double.IsFinite(curve.DomainEnd)))
            throw new ArgumentOutOfRangeException(nameof(curveDomain), "A finite curve interval is required.");
        var range = curveDomain ?? new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!(double.IsFinite(range.Length) && range.Min <= range.Max && range.Min >= curve.DomainStart && range.Max <= curve.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(curveDomain));
        return range;
    }

    private CurveSurfaceIntersectionResult IntersectAffineCurve(ICurve3d source, BSplineCurve curve, ParameterInterval range,
        Bounds2d bounds, double tolerance, AffineSurfaceChart chart, bool includePoints, CancellationToken cancellationToken)
    {
        List<CurveSurfacePointIntersection>? points = includePoints ? [] : null;
        var overlaps = new List<CurveSurfaceOverlap>();
        var plane = new Plane3d(chart.Frame.Origin, chart.Frame.ZAxis);
        foreach (var hit in curve.IntersectPlane(plane, range, Math.Max(chart.Resolution, tolerance)))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!hit.IsRange)
            {
                AppendPoint(hit);
                continue;
            }
            var piece = curve.Extract(hit.Parameters);
            var control = new Point3d[piece.ControlPoints.Length];
            for (var i = 0; i < control.Length; i++)
            {
                var uv = chart.ParametersOf(piece.ControlPoints[i]);
                control[i] = new(uv.X, uv.Y, 0);
            }
            var mapped = BSplineCurve.FromControlNet(piece.Degree, control, piece.Knots, piece.Weights);
            AppendUvContacts(source, mapped, bounds, Math.Max(chart.Resolution, tolerance), points, overlaps);
        }
        if (points is not null && tolerance > chart.Resolution)
            foreach (var candidate in curve.FindPlaneNearContacts(plane, range, tolerance, chart.Resolution))
            {
                var t = candidate.Parameters.Min;
                if (!overlaps.Any(overlap => overlap.CurveParameters.Contains(t)) &&
                    !points.Any(point => Math.Abs(point.CurveParameter - t) <= 1e-12 * range.Length &&
                        point.CurvePoint.OffsetFrom(candidate.Point).Length <= chart.Resolution))
                    AppendPoint(candidate);
            }

        return new(points?.OrderBy(hit => hit.CurveParameter).ToArray() ?? [], overlaps.ToArray());

        void AppendPoint(CurvePlaneIntersection hit)
        {
            if (points is not null && TryReadAffineContact(hit.Parameters.Min, hit.Side, hit.Point,
                chart.ParametersOf(hit.Point), bounds, Math.Max(chart.Resolution, tolerance), out var contact))
                points.Add(contact);
        }
    }

    // The circle fast path must not miss intersections of a slightly twisted patch with a nearly tangent circle.
    private bool HasExactAffineCircleChart()
    {
        if (DegreeU != 1 || DegreeV != 1 || !Weights.IsEmpty ||
            ControlPoints is not [var p00, var p01, var p10, var p11])
            return false;
        return SameDifference(p10.X, p00.X, p11.X, p01.X) && SameDifference(p10.Y, p00.Y, p11.Y, p01.Y) &&
            SameDifference(p10.Z, p00.Z, p11.Z, p01.Z);

        static bool SameDifference(double a, double b, double c, double d)
        {
            var first = a - b;
            if (!double.IsFinite(first) || first != c - d)
                return false;
            var remainder = CircleDifferenceError(a, b, first);
            return double.IsFinite(remainder) && remainder == CircleDifferenceError(c, d, first);
        }
    }

    private static double CircleDifferenceError(double a, double b, double difference)
    {
        var bPart = a - difference;
        var aPart = difference + bPart;
        return (a - aPart) + (bPart - b);
    }

    // Adapts the isolated circle contacts of intersect/api_intersectors.rs::intersect_curve_surface.
    private CurveSurfaceIntersectionResult IntersectAffineCircle(Circle3d circle, ParameterInterval range,
        Bounds2d bounds, double tolerance, AffineSurfaceChart chart)
    {
        if (!circle.Frame.IsValid())
            throw new NotSupportedException("Circle intersections require a finite unit frame.");
        var controls = ControlPoints;
        var p00 = controls[0];
        var p01 = controls[1];
        var p10 = controls[2];
        var normal = chart.Frame.ZAxis;
        var inclination = double.Hypot(normal.Dot(circle.Frame.XAxis), normal.Dot(circle.Frame.YAxis));
        if (inclination < Line3d.EffectiveZero)
            throw new NotSupportedException("Circle intersections require a nonparallel surface plane.");

        // Count roots with the unnormalized affine support so normalizing its axes cannot split a tangency.
        var origin = new RoundedVector3d(p00);
        var rawU = new RoundedVector3d(p10) - origin;
        var rawV = new RoundedVector3d(p01) - origin;
        var rawNormal = rawU.Cross(rawV);
        var a = rawNormal.Dot(new(circle.Frame.XAxis));
        var b = rawNormal.Dot(new(circle.Frame.YAxis));
        var center = new RoundedVector3d(circle.Center);
        var offset = rawNormal.Dot(origin - center);
        var discriminant = ((RoundedInterval)circle.Radius).Square() * (a.Square() + b.Square()) - offset.Square();
        if (discriminant.IsFinite && discriminant.High < 0)
            return new([], []);

        var edgeU = p10.OffsetFrom(p00);
        var edgeV = p01.OffsetFrom(p00);
        var centerFromCorner = circle.Center.OffsetFrom(p00);
        var centerOffset = center - origin;
        var xDeterminant = DeterminantStrength(rawNormal.X);
        var yDeterminant = DeterminantStrength(rawNormal.Y);
        var zDeterminant = DeterminantStrength(rawNormal.Z);
        var projection = xDeterminant >= yDeterminant && xDeterminant >= zDeterminant ? 0 : yDeterminant >= zDeterminant ? 1 : 2;
        var determinant = EnclosedComponent(rawNormal);
        var nominalDeterminant = Component(edgeU.Cross(edgeV));
        var relativeFrame = circle.Frame.Translate(default(Point3d).OffsetFrom(circle.Center));
        var points = new List<CurveSurfacePointIntersection>(3);
        var radius = circle.Radius;
        var limit = Math.Max(tolerance, radius * CertifiedGeometry.Gamma(64));
        if (discriminant.IsFinite && discriminant.Low > 0)
        {
            var (first, last, firstBox, lastBox) = ReadCircleSecants(a, b, offset, radius);
            var firstMayBeSeam = ContainsSeam(firstBox);
            var lastMayBeSeam = ContainsSeam(lastBox);
            var exactSeam = (firstMayBeSeam || lastMayBeSeam) && IsExactCircleSeam(circle, p00, p01, p10);
            if (exactSeam && firstMayBeSeam && lastMayBeSeam)
                throw new ArithmeticException("The circle seam cannot be separated from the other root.");
            var firstAngle = ReadAngle(first, firstBox, exactSeam && firstMayBeSeam);
            var lastAngle = ReadAngle(last, lastBox, exactSeam && lastMayBeSeam);
            if (firstAngle == lastAngle)
                throw new ArithmeticException("The circle intersections cannot be distinguished in parameter space.");
            AppendSeamAngles(firstAngle, first, firstBox);
            AppendSeamAngles(lastAngle, last, lastBox);
        }
        else
        {
            var tangent = CoordinateTangent(p00.X, p01.X, p10.X, circle.Center.X, circle.Frame.XAxis.X, circle.Frame.YAxis.X)
                ?? CoordinateTangent(p00.Y, p01.Y, p10.Y, circle.Center.Y, circle.Frame.XAxis.Y, circle.Frame.YAxis.Y)
                ?? CoordinateTangent(p00.Z, p01.Z, p10.Z, circle.Center.Z, circle.Frame.XAxis.Z, circle.Frame.YAxis.Z);
            if (tangent is not { } angle)
                throw new ArithmeticException("The circle tangency could not be distinguished from separation or two roots.");
            var tangentPoint = angle == 0 ? new Point2d(radius, 0) : angle == Math.PI ? new(-radius, 0) :
                new Point2d(0, angle < Math.PI ? radius : -radius);
            AppendSeamAngles(angle, tangentPoint, new(tangentPoint.X, tangentPoint.Y, default));
        }
        return new(points.OrderBy(hit => hit.CurveParameter).ToArray(), []);

        bool ContainsSeam(RoundedVector3d root) => root.X.Low <= radius && radius <= root.X.High &&
            root.Y.Low <= 0 && root.Y.High >= 0;

        double ReadAngle(Point2d local, RoundedVector3d root, bool seam)
        {
            if (seam)
                return 0;
            var principal = Math.Atan2(local.Y, local.X);
            var angle = principal < 0 ? principal + Math.Tau : principal;
            var unresolvedSeamSide = local.X > 0 && (principal < 0 ? root.Y.High >= 0 : root.Y.Low <= 0);
            if (!(angle > 0 && angle < Math.Tau) || unresolvedSeamSide ||
                !CertifiedCurveSegments.TrySinCos(angle, out var trig))
                throw new ArithmeticException("A circle intersection parameter could not be represented.");
            var xError = (root.X - trig.Cos * radius).Magnitude;
            var yError = (root.Y - trig.Sin * radius).Magnitude;
            // A large patch or loose distance tolerance cannot certify a coarse source angle.
            var accuracy = Math.Min(limit, radius * 1e-8);
            if (!(((RoundedInterval)xError + yError).High <= accuracy))
                throw new ArithmeticException("The intrinsic circle intersection angle could not be certified.");
            return angle;
        }

        void AppendSeamAngles(double angle, Point2d root, RoundedVector3d rootBox)
        {
            if (angle == 0)
            {
                root = new(radius, 0);
                rootBox = new(radius, 0, default);
            }
            Append(angle, root, rootBox);
            if (angle == 0)
                Append(Math.Tau, root, rootBox);
        }

        void Append(double angle, Point2d root, RoundedVector3d rootBox)
        {
            if (angle < range.Min || angle > range.Max || points.Any(hit => hit.CurveParameter == angle))
                return;
            // Invert the authored edges on the strongest certified coordinate projection.
            var shiftedRoot = centerFromCorner.Add(relativeFrame.EvaluatePlane(root).OffsetFrom(default));
            var shiftedBox = centerOffset + new RoundedVector3d(circle.Frame.XAxis) * rootBox.X +
                new RoundedVector3d(circle.Frame.YAxis) * rootBox.Y;
            var u = Component(shiftedRoot.Cross(edgeV)) / nominalDeterminant;
            var v = Component(edgeU.Cross(shiftedRoot)) / nominalDeterminant;
            var uRange = EnclosedComponent(shiftedBox.Cross(rawV)).TightDivide(determinant);
            var vRange = EnclosedComponent(rawU.Cross(shiftedBox)).TightDivide(determinant);
            var surfaceU = ReadUvRange(u, uRange, chart.U);
            var surfaceV = ReadUvRange(v, vRange, chart.V);
            var uv = new Point2d(chart.U.Evaluate(u), chart.V.Evaluate(v));
            var point = circle.Evaluate(angle);
            if (!point.IsFinite || !double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
                throw new ArithmeticException("A circle intersection witness could not be represented.");
            var side = angle == Math.Tau ? SplineKnotSide.Left : SplineKnotSide.Right;
            if (TryReadAffineContact(angle, side, point, uv, bounds, limit, out var contact))
                points.Add(contact);
            else if (surfaceU.Low <= bounds.U.Max && bounds.U.Min <= surfaceU.High &&
                     surfaceV.Low <= bounds.V.Max && bounds.V.Min <= surfaceV.High)
                throw new ArithmeticException("The evaluated circle and surface do not retain the intersection witness.");
        }

        RoundedInterval EnclosedComponent(RoundedVector3d vector) => projection switch { 0 => vector.X, 1 => vector.Y, _ => vector.Z };
        double Component(Vector3d vector) => projection switch { 0 => vector.X, 1 => vector.Y, _ => vector.Z };

        static double DeterminantStrength(RoundedInterval value) =>
            value.IsFinite ? Math.Max(0, Math.Max(value.Low, -value.High)) : 0;

        static RoundedInterval ReadUvRange(double fraction, RoundedInterval enclosed, ParameterInterval domain)
        {
            var error = (enclosed - fraction).Magnitude;
            var mapped = (RoundedInterval)domain.Min + enclosed * ((RoundedInterval)domain.Max - domain.Min);
            if (!double.IsFinite(fraction) || !enclosed.IsFinite || !(error <= 1e-8 * Math.Max(1, Math.Abs(fraction))) ||
                !mapped.IsFinite)
                throw new ArithmeticException("The affine surface parameters could not be certified.");
            return mapped;
        }

        double? CoordinateTangent(double coordinate, double alongU, double alongV, double center, double x, double y)
        {
            if (coordinate != alongU || coordinate != alongV)
                return null;
            var separation = coordinate - center;
            if (Math.Abs(separation) != circle.Radius || CircleDifferenceError(coordinate, center, separation) != 0)
                return null;
            if (Math.Abs(x) == 1 && y == 0)
                return separation * x > 0 ? 0 : Math.PI;
            if (x == 0 && Math.Abs(y) == 1)
                return separation * y > 0 ? Math.PI / 2 : 1.5 * Math.PI;
            return null;
        }
    }

    private static (Point2d First, Point2d Last, RoundedVector3d FirstBox, RoundedVector3d LastBox) ReadCircleSecants(
        RoundedInterval a, RoundedInterval b, RoundedInterval offset, double radius)
    {
        var scale = Math.Max(a.Magnitude, b.Magnitude);
        a = a.TightDivide(scale);
        b = b.TightDivide(scale);
        offset = offset.TightDivide(scale);
        var length = new RoundedVector3d(a, b, default).ScaledLength();
        var x = a.TightDivide(length);
        var y = b.TightDivide(length);
        var distance = offset.TightDivide(length);
        var chordSquared = ((RoundedInterval)radius).Square() - distance.Square();
        if (!chordSquared.IsFinite || !(chordSquared.Low > 0))
            throw new ArithmeticException("The two circle intersections could not be enclosed.");

        var halfChord = RoundedInterval.Outward(Math.Sqrt(chordSquared.Low), Math.Sqrt(chordSquared.High));
        var foot = new RoundedVector3d(x * distance, y * distance, default);
        var cross = new RoundedVector3d(default(RoundedInterval) - y, x, default) * halfChord;
        var midpointX = Midpoint(a);
        var midpointY = Midpoint(b);
        var midpointLength = double.Hypot(midpointX, midpointY);
        var nx = midpointX / midpointLength;
        var ny = midpointY / midpointLength;
        var signedDistance = Midpoint(offset) / midpointLength;
        var lineOrigin = new Point2d(nx * signedDistance, ny * signedDistance);
        var lineDirection = new Vector2d(-ny, nx);
        Span<double> parameters = stackalloc double[2];
        if (!CircularLineIntersection.TryGetParameters(lineOrigin, lineDirection, radius, parameters, out var count, 0) || count != 2)
            throw new ArithmeticException("The two circle intersections could not be represented.");
        return (lineOrigin.Along(lineDirection, parameters[0]), lineOrigin.Along(lineDirection, parameters[1]),
            foot - cross, foot + cross);

        static double Midpoint(RoundedInterval value) => .5 * value.Low + .5 * value.High;
    }

    private static bool IsExactCircleSeam(Circle3d circle, Point3d p00, Point3d p01, Point3d p10)
    {
        var u = Difference(p10, p00);
        var v = Difference(p01, p00);
        var x = u.Y * v.Z - u.Z * v.Y;
        var y = u.Z * v.X - u.X * v.Z;
        var z = u.X * v.Y - u.Y * v.X;
        var centerOffset = Difference(p00, circle.Center);
        var axis = circle.Frame.XAxis;
        var offset = x * centerOffset.X + y * centerOffset.Y + z * centerOffset.Z;
        var alongX = x * ExactInteger(axis.X) + y * ExactInteger(axis.Y) + z * ExactInteger(axis.Z);
        // Integer coordinates use the common quantum 2^-1074. The radius product adds one factor of it.
        return (offset << 1074) == ExactInteger(circle.Radius) * alongX;

        static (BigInteger X, BigInteger Y, BigInteger Z) Difference(Point3d a, Point3d b) =>
            (ExactInteger(a.X) - ExactInteger(b.X), ExactInteger(a.Y) - ExactInteger(b.Y), ExactInteger(a.Z) - ExactInteger(b.Z));

        static BigInteger ExactInteger(double value)
        {
            var bits = (ulong)BitConverter.DoubleToInt64Bits(value);
            var exponent = (int)((bits >> 52) & 0x7ff);
            var significand = bits & 0x000f_ffff_ffff_ffff;
            BigInteger magnitude = exponent == 0 ? significand : (BigInteger)(significand | (1UL << 52)) << (exponent - 1);
            return (bits >> 63) == 0 ? magnitude : -magnitude;
        }
    }

    private bool TryReadAffineContact(double parameter, SplineKnotSide side, Point3d point, Point2d unboundedUv,
        Bounds2d bounds, double tolerance, out CurveSurfacePointIntersection contact)
    {
        var uv = ClampUv(unboundedUv, bounds);
        var position = Evaluate(uv.X, uv.Y);
        if (!(position.OffsetFrom(point).Length <= tolerance))
        {
            contact = default;
            return false;
        }
        contact = MakeSurfaceContact(parameter, side, point, uv, position, bounds);
        return true;
    }

    private void AppendUvContacts(ICurve3d source, BSplineCurve uvCurve, Bounds2d bounds, double tolerance,
        List<CurveSurfacePointIntersection>? points, List<CurveSurfaceOverlap> overlaps)
    {
        var start = uvCurve.DomainStart;
        var end = uvCurve.DomainEnd;
        var (ranges, sites, uvResolution) = ClipUvCurveToRectangle(uvCurve, bounds);
        foreach (var overlap in ranges)
            overlaps.Add(new(source, new CurveOnSurface(this, uvCurve.Extract(overlap), bounds)));
        if (points is null)
            return;
        foreach (var t in sites)
        {
            if (ranges.Any(interval => interval.Contains(t)))
                continue;
            AppendSite(t, t == end ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (start < t && t < end && uvCurve.HasPointQueryBreak(t))
                AppendSite(t, SplineKnotSide.Left);
        }

        void AppendSite(double t, SplineKnotSide side)
        {
            var uv = uvCurve.Evaluate(t, side);
            if (!bounds.Contains(new(uv.X, uv.Y), uvResolution))
                return;
            var clamped = ClampUv(new(uv.X, uv.Y), bounds);
            var target = Evaluate(clamped.X, clamped.Y);
            var point = source.Evaluate(t, side);
            if (target.OffsetFrom(point).Length <= tolerance)
                points.Add(MakeSurfaceContact(t, side, point, clamped, target, bounds));
        }
    }

    internal static (List<ParameterInterval> Ranges, double[] Sites, double Resolution) ClipUvCurveToRectangle(
        BSplineCurve uvCurve, Bounds2d bounds)
    {
        var start = uvCurve.DomainStart;
        var end = uvCurve.DomainEnd;
        var min = bounds.Min;
        var max = bounds.Max;
        var cuts = new SortedSet<double> { start, end };
        foreach (var knot in uvCurve.Knots)
            if (start < knot && knot < end && uvCurve.HasPointQueryBreak(knot))
                cuts.Add(knot);
        Plane3d[] boundaries =
        [
            new(new(min.X, 0, 0), new(1, 0, 0)), new(new(max.X, 0, 0), new(1, 0, 0)),
            new(new(0, min.Y, 0), new(0, 1, 0)), new(new(0, max.Y, 0), new(0, 1, 0)),
        ];
        var uvResolution = 64 * (double.BitIncrement(1d) - 1) *
            Math.Max(1, Math.Max(Math.Max(Math.Abs(min.X), Math.Abs(max.X)), Math.Max(Math.Abs(min.Y), Math.Abs(max.Y))));
        foreach (var boundary in boundaries)
            foreach (var hit in uvCurve.IntersectPlane(boundary, coplanarTolerance: uvResolution))
            {
                cuts.Add(hit.Parameters.Min);
                cuts.Add(hit.Parameters.Max);
            }
        var sites = cuts.ToArray();
        var ranges = new List<ParameterInterval>();
        for (var i = 1; i < sites.Length; i++)
        {
            var from = sites[i - 1];
            var to = sites[i];
            var sample = uvCurve.Evaluate(double.Lerp(from, to, .5));
            if (!bounds.Contains(new(sample.X, sample.Y), uvResolution))
                continue;
            if (ranges.Count > 0 && ranges[^1].Max == from && !uvCurve.HasPointQueryBreak(from))
                ranges[^1] = new(ranges[^1].Min, to);
            else
                ranges.Add(new(from, to));
        }
        return (ranges, sites, uvResolution);
    }

    private static Point2d ClampUv(Point2d point, Bounds2d bounds) => new(bounds.U.Clamp(point.X), bounds.V.Clamp(point.Y));

    private static CurveSurfacePointIntersection MakeSurfaceContact(double parameter, SplineKnotSide side, Point3d point,
        Point2d uv, Point3d target, Bounds2d bounds) =>
        new(parameter, side, uv, point, target, uv.X == bounds.Max.X ? SplineKnotSide.Left : SplineKnotSide.Right,
            uv.Y == bounds.Max.Y ? SplineKnotSide.Left : SplineKnotSide.Right);
}
