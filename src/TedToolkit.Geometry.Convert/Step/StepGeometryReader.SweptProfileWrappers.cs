// Adapts swept profile replication in solidcore-step/src/topology.rs and read.rs. See NOTICE.

using System.Numerics;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private ICurve3d ReadWrappedSweepProfile(ICurve3d profile, ulong parentSurfaceId)
    {
        if (profile is not (StepTrimmedCurve or StepCurveReplica))
            return profile;

        // The raw parent has already read and resolved its trim selections. The replica uses the
        // underlying carrier's chart and parameter, as native topology::replicate does.
        var parent = RequireEntity(parentSurfaceId);
        return ReadBasis(ReferenceAt(parent, 1, "sweep profile"), depth: 0);

        ICurve3d ReadBasis(ulong id, int depth)
        {
            if (depth > MaxGeometryDepth)
                throw new StepGeometryException(id, "The swept profile wrappers are nested too deeply.");
            var entity = RequireEntity(id);
            if (entity.FindRecord("B_SPLINE_CURVE") is not null ||
                entity.Name is "B_SPLINE_CURVE_WITH_KNOTS" or "BEZIER_CURVE" or "UNIFORM_CURVE" or "QUASI_UNIFORM_CURVE")
                return ReadSplineCurve(entity, chartScale: null);
            switch (entity.Name)
            {
                case "LINE" or "CIRCLE" or "ELLIPSE":
                    return ReadAnalyticCurve(entity, openConicInterval: null);
                case "POLYLINE":
                    return ReadPolyline(entity, chartScale: null);
                case "TRIMMED_CURVE" or "SURFACE_CURVE" or "SEAM_CURVE" or "INTERSECTION_CURVE" or "BOUNDED_SURFACE_CURVE":
                    return ReadBasis(ReferenceAt(entity, 1, "wrapped sweep profile basis"), depth + 1);
                case "CURVE_REPLICA":
                {
                    var basis = ReadBasis(ReferenceAt(entity, 1, "curve replica parent"), depth + 1);
                    var (transform, scale, mirrors) = ReadSimilarity(ReferenceAt(entity, 2, "curve replica transformation"),
                        out var orientation);
                    if (mirrors)
                        throw new NotSupportedException($"STEP instance #{id} mirrors a wrapped sweep profile.");
                    return MoveWrappedSweepBasis(id, basis, transform, orientation, scale);
                }
                default:
                    throw new NotSupportedException($"STEP instance #{id} has an unsupported wrapped sweep profile '{entity.Name}'.");
            }
        }
    }

    private static ICurve3d MoveWrappedSweepBasis(ulong id, ICurve3d basis, Transform3d transform, Transform3d orientation,
        double scale)
    {
        const double profileTolerance = 1e-9;
        if (basis is Polyline3d polyline)
            return MovePolyline(polyline);
        if (basis is BSplineCurve spline)
            return MoveSpline(spline);
        if (basis is Ellipse3d ellipse)
        {
            if (!Frame3d.TryReadOrthonormalAxes(transform.Transform(ellipse.Center), orientation.Transform(ellipse.Frame.XAxis),
                orientation.Transform(ellipse.Frame.YAxis), out var frame))
                throw PrecisionError();
            var xRadius = ScaleSemiaxis(ellipse.XRadius);
            var yRadius = ScaleSemiaxis(ellipse.YRadius);
            if (xRadius.CompareTo(yRadius) != ellipse.XRadius.CompareTo(ellipse.YRadius))
                throw new StepGeometryException(id, "The wrapped sweep replica cannot preserve the distinct ellipse semiaxes.");

            var x = frame.XAxis.Scale(xRadius);
            var y = frame.YAxis.Scale(yRadius);
            CheckScaledComponents(frame.XAxis, xRadius, x);
            CheckScaledComponents(frame.YAxis, yRadius, y);
            CheckComponent(ellipse.Frame.XAxis.Scale(ellipse.XRadius), x);
            CheckComponent(ellipse.Frame.YAxis.Scale(ellipse.YRadius), y);
            CheckOrigin(ellipse.Center, frame.Origin, ConicVariation(x, y), Math.Min(xRadius, yRadius));
            CheckCardinalOffset(frame.Origin, x);
            CheckCardinalOffset(frame.Origin, x.Scale(-1));
            CheckCardinalOffset(frame.Origin, y);
            CheckCardinalOffset(frame.Origin, y.Scale(-1));
            return new Ellipse3d(frame, xRadius, yRadius);
        }

        var mapped = MoveEdgeSupport(id, basis, transform, scale);
        switch (basis, mapped)
        {
            case (Line3d sourceLine, Line3d line):
                CheckComponent(sourceLine.Direction, line.Direction);
                CheckOrigin(sourceLine.Origin, line.Origin, line.Direction);
                return line;
            case (Circle3d sourceCircle, Circle3d { Radius: > 0 } circle):
            {
                var x = circle.Frame.XAxis.Scale(circle.Radius);
                var y = circle.Frame.YAxis.Scale(circle.Radius);
                CheckComponent(sourceCircle.Frame.XAxis.Scale(sourceCircle.Radius), x);
                CheckComponent(sourceCircle.Frame.YAxis.Scale(sourceCircle.Radius), y);
                CheckOrigin(sourceCircle.Center, circle.Center, ConicVariation(x, y));
                return circle;
            }
            default:
                throw new StepGeometryException(id, "The wrapped sweep replica cannot retain its line or circle carrier precision.");
        }

        Polyline3d MovePolyline(Polyline3d source)
        {
            var authored = source.Points;
            var points = new Point3d[authored.Length];
            var originalByMoved = new Dictionary<Point3d, Point3d>(points.Length);
            for (var i = 0; i < points.Length; i++)
            {
                var point = transform.Transform(authored[i]);
                if (!point.IsFinite)
                    throw PrecisionError();
                if (!originalByMoved.TryAdd(point, authored[i]) && originalByMoved[point] != authored[i])
                    throw new StepGeometryException(id, "Distinct vertices collapse in the wrapped sweep polyline at the available precision.");
                points[i] = point;
                if (i == 0 || authored[i] == authored[i - 1])
                    continue;

                var turned = orientation.Transform(authored[i].OffsetFrom(authored[i - 1]));
                var expected = turned.Scale(scale);
                CheckScaledComponents(turned, scale, expected);
                var observed = point.OffsetFrom(points[i - 1]);
                if (!observed.IsFinite || !(observed.Subtract(expected).MaximumMagnitude / expected.MaximumMagnitude <= profileTolerance))
                    throw PrecisionError();

                // Both exact affine endpoint residuals bound the displacement on this whole segment.
                CheckOrigin(authored[i - 1], points[i - 1], expected, checkActiveOrdinate: true);
                CheckOrigin(authored[i], point, expected, checkActiveOrdinate: true);
            }
            return new Polyline3d(points);
        }

        BSplineCurve MoveSpline(BSplineCurve source)
        {
            var controls = source.ControlPoints;
            var points = new Point3d[controls.Length];
            var originalByMoved = new Dictionary<Point3d, Point3d>(points.Length);
            var degree = source.Degree;
            var count = degree + 1;
            var active = new SweepSplineControl[count];
            var bounds = new (BigInteger Extent, BigInteger Error, BigInteger Magnitude)[3];
            var knots = source.Knots;
            var one = ExactProduct(1, 1, 1);
            var relative = ExactProduct(profileTolerance, 1, 1);
            var arithmetic = ExactProduct(CertifiedGeometry.Gamma(8 + 4 * count), 1, 1);
            var translation = transform.Origin;
            for (var i = 0; i < points.Length; i++)
            {
                var point = controls[i];
                var moved = points[i] = transform.Transform(point);
                CheckMovedControl(id, originalByMoved, point, moved);
                var slot = i % count;
                active[slot] = ReadSweepSplineControl(point, moved, translation, orientation, scale);
                if (IsSweepSplineTangentActive(source, i))
                    CheckSweepSplineTangent(id, active[(i - 1) % count], active[slot], one, relative, orientation, scale);
                if (i < degree || knots[i] == knots[i + 1])
                    continue;

                // A positive rational basis keeps every image and its placement error in the hull
                // of the active controls. Check small spans independently of the rest of the curve.
                var largestExtent = BigInteger.Zero;
                for (var axis = 0; axis < 3; axis++)
                {
                    var first = active[0].GetOrdinate(axis);
                    var minimum = first.Exact;
                    var maximum = minimum;
                    var error = first.Error;
                    var magnitude = first.Magnitude;
                    for (var j = 1; j < count; j++)
                    {
                        var control = active[j].GetOrdinate(axis);
                        minimum = BigInteger.Min(minimum, control.Exact);
                        maximum = BigInteger.Max(maximum, control.Exact);
                        error = BigInteger.Max(error, control.Error);
                        magnitude = BigInteger.Max(magnitude, control.Magnitude);
                    }
                    var extent = maximum - minimum;
                    largestExtent = BigInteger.Max(largestExtent, extent);
                    bounds[axis] = (extent, error, magnitude);
                }
                foreach (var (extent, error, magnitude) in bounds)
                    if (error * one > (extent.IsZero ? largestExtent : extent) * relative ||
                        !extent.IsZero && magnitude * arithmetic > extent * relative)
                        throw PrecisionError();
            }
            return BSplineCurve.FromControlNet(degree, points, knots, source.Weights);
        }

        double ScaleSemiaxis(double radius)
        {
            var scaled = radius * scale;
            if (!(scaled > 0 && double.IsFinite(scaled)))
                throw new StepGeometryException(id, "The wrapped sweep ellipse requires finite positive semiaxes.");
            var exact = ScaledNumber.From(radius).Multiply(ScaledNumber.From(scale));
            var allowance = exact.Multiply(ScaledNumber.From(CertifiedGeometry.Gamma(16)));
            if (!exact.Subtract(ScaledNumber.From(scaled)).MagnitudeWithin(allowance))
                throw new StepGeometryException(id, "The wrapped sweep replica loses precision in an ellipse semiaxis.");
            return scaled;
        }

        static Vector3d ConicVariation(Vector3d x, Vector3d y) =>
            new(double.Hypot(x.X, y.X), double.Hypot(x.Y, y.Y), double.Hypot(x.Z, y.Z));

        void CheckComponent(Vector3d input, Vector3d output) => CheckScaledComponents(orientation.Transform(input), scale, output);

        void CheckScaledComponents(Vector3d input, double multiplier, Vector3d output)
        {
            if (!input.IsFinite || !output.IsFinite || output == default)
                throw PrecisionError();
            var factor = ScaledNumber.From(multiplier);
            var allowance = ScaledNumber.From(input.MaximumMagnitude).Multiply(factor)
                .Multiply(ScaledNumber.From(CertifiedGeometry.Gamma(32)));
            if (!Matches(input.X, output.X) || !Matches(input.Y, output.Y) || !Matches(input.Z, output.Z))
                throw PrecisionError();

            bool Matches(double component, double actual) => ScaledNumber.From(component).Multiply(factor)
                .Subtract(ScaledNumber.From(actual)).MagnitudeWithin(allowance);
        }

        void CheckCardinalOffset(Point3d origin, Vector3d offset)
        {
            var observed = origin.Along(offset, 1).OffsetFrom(origin);
            if (!observed.IsFinite || !(observed.Subtract(offset).MaximumMagnitude / offset.MaximumMagnitude <= profileTolerance))
                throw PrecisionError();
        }

        void CheckOrigin(Point3d origin, Point3d result, Vector3d variation, double? constantCoordinateScale = null,
            bool checkActiveOrdinate = false)
        {
            // Include each contribution to the placement so a small result after cancellation
            // does not hide loss in a preceding replica step.
            var x = transform.XAxis.Scale(origin.X);
            var y = transform.YAxis.Scale(origin.Y);
            var z = transform.ZAxis.Scale(origin.Z);
            var translation = transform.Origin;
            var ratio = profileTolerance / CertifiedGeometry.Gamma(32);
            if (!variation.IsFinite ||
                !Resolved(x.X, y.X, z.X, orientation.XAxis.X, orientation.YAxis.X, orientation.ZAxis.X,
                    translation.X, result.X, variation.X) ||
                !Resolved(x.Y, y.Y, z.Y, orientation.XAxis.Y, orientation.YAxis.Y, orientation.ZAxis.Y,
                    translation.Y, result.Y, variation.Y) ||
                !Resolved(x.Z, y.Z, z.Z, orientation.XAxis.Z, orientation.YAxis.Z, orientation.ZAxis.Z,
                    translation.Z, result.Z, variation.Z))
                throw PrecisionError();

            bool Resolved(double a, double b, double c, double axisX, double axisY, double axisZ,
                double shift, double center, double extent)
            {
                if (extent != 0 && !checkActiveOrdinate)
                {
                    var magnitude = Math.Max(Math.Abs(center), Math.Max(Math.Abs(shift),
                        Math.Max(Math.Abs(a), Math.Max(Math.Abs(b), Math.Abs(c)))));
                    return magnitude / Math.Abs(extent) <= ratio;
                }

                // Measure placement error before bounding interpolation in the represented segment.
                // Terms that cancel in the exact affine sum do not affect interpolation.
                var residual = ExactProduct(axisX, origin.X, scale) + ExactProduct(axisY, origin.Y, scale) +
                    ExactProduct(axisZ, origin.Z, scale) + ExactProduct(shift, 1, 1) - ExactProduct(center, 1, 1);
                var allowance = extent == 0 ? constantCoordinateScale ?? variation.MaximumMagnitude : Math.Abs(extent);
                return BigInteger.Abs(residual) <= ExactProduct(allowance, profileTolerance, 1) &&
                    (extent == 0 || Math.Abs(center) / Math.Abs(extent) <= ratio);
            }
        }

        StepGeometryException PrecisionError() => new(id, "The wrapped sweep replica cannot preserve its local profile at the available precision.");
    }

    private readonly record struct SweepSplineOrdinate(BigInteger Exact, BigInteger Represented, BigInteger Error, BigInteger Magnitude);

    private readonly record struct SweepSplineControl(Point3d Source, SweepSplineOrdinate X, SweepSplineOrdinate Y, SweepSplineOrdinate Z)
    {
        internal SweepSplineOrdinate GetOrdinate(int axis) => axis switch
        {
            0 => X,
            1 => Y,
            _ => Z,
        };
    }

    private static SweepSplineControl ReadSweepSplineControl(Point3d source, Point3d moved, Point3d translation,
        Transform3d orientation, double scale)
    {
        return new(
            source,
            ReadOrdinate(moved.X, translation.X, orientation.XAxis.X, orientation.YAxis.X, orientation.ZAxis.X),
            ReadOrdinate(moved.Y, translation.Y, orientation.XAxis.Y, orientation.YAxis.Y, orientation.ZAxis.Y),
            ReadOrdinate(moved.Z, translation.Z, orientation.XAxis.Z, orientation.YAxis.Z, orientation.ZAxis.Z));

        SweepSplineOrdinate ReadOrdinate(double output, double shift, double x, double y, double z)
        {
            var exact = ExactProduct(x, source.X, scale) + ExactProduct(y, source.Y, scale) +
                ExactProduct(z, source.Z, scale) + ExactProduct(shift, 1, 1);
            var represented = ExactProduct(output, 1, 1);
            return new(exact, represented, BigInteger.Abs(exact - represented), BigInteger.Abs(represented));
        }
    }

    // Only test pairs whose degree-(p-1) derivative basis overlaps the active domain.
    private static bool IsSweepSplineTangentActive(BSplineCurve spline, int index) => index > 0 &&
        Math.Max(spline.Knots[index], spline.DomainStart) < Math.Min(spline.Knots[index + spline.Degree], spline.DomainEnd);

    private static void CheckSweepSplineTangent(ulong id, SweepSplineControl before, SweepSplineControl after,
        BigInteger one, BigInteger relative, Transform3d orientation, double scale)
    {
        // A span hull can retain its extent even after a much shorter tangent has lost an ordinate.
        for (var axis = 0; axis < 3; axis++)
        {
            var u = before.GetOrdinate(axis);
            var v = after.GetOrdinate(axis);
            var expected = v.Exact - u.Exact;
            var represented = v.Represented - u.Represented;
            var error = BigInteger.Abs(represented - expected) * one;
            var magnitude = BigInteger.Abs(expected);
            if (error <= magnitude * relative)
                continue;

            // A nearly canceled dot product can be zero at the precision of the linear map.
            // This allowance depends only on this row's terms for the adjacent control difference.
            var (x, y, z) = axis switch
            {
                0 => (orientation.XAxis.X, orientation.YAxis.X, orientation.ZAxis.X),
                1 => (orientation.XAxis.Y, orientation.YAxis.Y, orientation.ZAxis.Y),
                _ => (orientation.XAxis.Z, orientation.YAxis.Z, orientation.ZAxis.Z),
            };
            var terms = Magnitude(x, before.Source.X, after.Source.X) + Magnitude(y, before.Source.Y, after.Source.Y) +
                Magnitude(z, before.Source.Z, after.Source.Z);
            var roundoff = terms * ExactProduct(CertifiedGeometry.Gamma(6), 1, 1);
            if (magnitude * one > roundoff || error > roundoff)
                throw new StepGeometryException(id, "The sweep replica cannot preserve its local profile tangent at the available precision.");
        }

        BigInteger Magnitude(double coefficient, double first, double last) =>
            BigInteger.Abs(ExactProduct(coefficient, last, scale) - ExactProduct(coefficient, first, scale));
    }

    // Three finite doubles have an exact product in integer multiples of 2^(-3 * 1074).
    // Align the sums and the tolerance on that scale, including subnormal values.
    private static BigInteger ExactProduct(double first, double second, double third)
    {
        if (first == 0 || second == 0 || third == 0)
            return BigInteger.Zero;
        var a = Read(first);
        var b = Read(second);
        var c = Read(third);
        return ((BigInteger)a.Significand * b.Significand * c.Significand) << (a.Shift + b.Shift + c.Shift);

        static (long Significand, int Shift) Read(double value)
        {
            var bits = BitConverter.DoubleToInt64Bits(value);
            var exponent = (int)((bits >> 52) & 0x7ff);
            var significand = bits & 0x000fffffffffffffL;
            if (exponent != 0)
                significand |= 1L << 52;
            return (bits < 0 ? -significand : significand, Math.Max(1, exponent) - 1);
        }
    }
}
