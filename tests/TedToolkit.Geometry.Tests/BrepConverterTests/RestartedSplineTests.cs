using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class RestartedSplineTests
{
    private static readonly double[] QuadraticKnots = [2, 2, 2, 5, 5, 8, 8, 8];
    private static readonly Point3d[] Square = [default, new(1, 0, 0), new(1, 1, 0), new(0, 1, 0), default];

    [Test]
    public async Task Should_preserve_both_sides_of_the_closed_spline_including_knot_speeds()
    {
        var rust = await ReadRust();
        var weighted = new HomogeneousBSplineCurve(2,
            [new(new(2, 0, 0), 2), new(new(2, 4, 0), 2), new(new(4, 0, 0), 2), new(new(1, -2, 0), 1), new(new(1, 0, 0), 1)],
            QuadraticKnots);
        var polynomial = new BSplineCurve(2, [default, new(1, 2, 0), new(2, 0, 0), new(1, -2, 0), default], QuadraticKnots);
        var polyline = new Polyline3d(Square);
        var unclamped = BSplineCurve.FromControlNet(2, [.. Square, new(1, 0, 0)], [-2, -1, 0, 1, 2, 3, 4, 5, 6]);
        (string Name, ICurve3d Source, double Start, ICurve3d Rotated)[] cases =
        [
            ("weighted-cut", weighted, 4.25, weighted.MoveSeam(4.25)),
            ("weighted-knot", weighted, 5, weighted.MoveSeam(5)),
            ("spline-cut", polynomial, 4.25, polynomial.MoveSeam(4.25)),
            ("spline-knot", polynomial, 5, polynomial.MoveSeam(5)),
            ("polyline-cut", polyline, 1.25, polyline.MoveSeam(1.25)),
            ("polyline-knot", polyline, 2, polyline.MoveSeam(2)),
            ("unclamped", unclamped, .5, unclamped.MoveSeam(.5)),
        ];
        foreach (var (name, source, start, rotated) in cases)
        {
            await CompareRust(name, rotated, rust[name]);
            if (rotated is BSplineCurve spline)
                await Assert.That(spline.Weights.Length).IsEqualTo(0);
        }
        if (!weighted.TryToBSplineCurve(out var cartesian))
            throw new InvalidOperationException("The test net should have finite Cartesian controls.");
        var weightedSpline = cartesian.MoveSeam(4.25);
        await Assert.That(weightedSpline.Weights.Length).IsEqualTo(weightedSpline.ControlPoints.Length);
        await CompareRust("weighted Cartesian cut", weightedSpline, rust["weighted-cut"]);
        await Assert.That(weighted.DomainStart).IsEqualTo(2d);
        await Assert.That(weighted.DomainEnd).IsEqualTo(8d);
        await Assert.That(weighted.Knots.ToArray().SequenceEqual(QuadraticKnots)).IsTrue();
    }

    [Test]
    public async Task Should_match_the_pinned_seam_closure_rule_at_rounding_scale()
    {
        var rust = await ReadRust();
        Point3d[] decimals = [new(.1, -.2, .3), new(.1, -.2, 0), new(1e8, .1, 1e-8), new(1e-100, -2e-100, 3e-100)];
        for (var index = 0; index < decimals.Length; index++)
        {
            var point = decimals[index];
            var source = Rounded(point, 3);
            var atSpan = source.MoveSeam(4.25);
            var atKnot = source.MoveSeam(5);
            await CompareRust($"decimal {index} span", atSpan, rust[$"decimal-{index}-span"]);
            await CompareRust($"decimal {index} knot", atKnot, rust[$"decimal-{index}-knot"]);
            AssertMapped(source, atSpan, 4.25, samples: 128);
            AssertMapped(source, atKnot, 5, samples: 128);
            var end = point with { Y = point.Y + RoundingGap(point.Y) };
            Action gap = () => Rounded(point, 3, end).MoveSeam(4.25);
            await Assert.That(gap).Throws<InvalidOperationException>();
        }

        var state = 0x6a09_e667_f3bc_c909UL;
        var counts = new double[4];
        foreach (var scale in new[] { 1e-100, 1d, 1e100 })
        {
            for (var i = 0; i < 64; i++)
            {
                var point = new Point3d(Coordinate() * scale, Coordinate() * scale, Coordinate() * scale);
                double[] xyz = [point.X, point.Y, point.Z];
                double[] weights = [Math.Sqrt(.5), 3];
                for (var w = 0; w < weights.Length; w++)
                {
                    var weight = weights[w];
                    if (xyz.Any(x => x * weight / weight != x))
                        counts[2 + w]++;
                    var curve = Rounded(point, weight);
                    foreach (var start in new[] { 4.25, 5 })
                    {
                        AssertMapped(curve, curve.MoveSeam(start), start);
                        counts[0]++;
                    }
                    for (var axis = 0; axis < xyz.Length; axis++)
                    {
                        var end = (double[])xyz.Clone();
                        end[axis] += RoundingGap(xyz[axis]);
                        var open = Rounded(point, weight, new(end[0], end[1], end[2]));
                        Action move = () => open.MoveSeam(4.25);
                        await Assert.That(move).Throws<InvalidOperationException>();
                        counts[1]++;
                    }
                }
            }
        }
        await Assert.That(counts.SequenceEqual(rust["randomized"])).IsTrue();

        double Coordinate()
        {
            state = unchecked(state * 6364136223846793005UL + 1442695040888963407UL);
            var value = BitConverter.UInt64BitsToDouble(0x3ff0_0000_0000_0000UL | (state >> 12)) - .75;
            return (state & 1) == 0 ? value : -value;
        }
    }

    [Test]
    public async Task Should_reject_nonclosed_unsupported_or_out_of_domain_input()
    {
        var rust = await ReadRust();
        var polyline = new Polyline3d(Square);
        foreach (var t in new[] { 0, 4, double.NaN })
        {
            Action outside = () => polyline.MoveSeam(t);
            await Assert.That(outside).Throws<ArgumentOutOfRangeException>();
        }
        Action unsupported = () => BrepConverter.WithClosedSplineEdgeForm(
            new(new SegmentRecord(default, new(1, 1, 1)), 0, 1, 0, 1, false, null));
        await Assert.That(unsupported).Throws<NotSupportedException>();
        Action open = () => new Polyline3d([default, new(1, 1, 0), new(0, 1e-8, 0)]).MoveSeam(1);
        await Assert.That(open).Throws<InvalidOperationException>();
        Action malformed = () => new BSplineCurve(1, [default, new(1, 1, 1)], [0, 1]);
        await Assert.That(malformed).Throws<ArgumentException>();
        Action negative = () => new HomogeneousBSplineCurve(1,
            [new(default, 1), new(new(1, 1, 0), -1), new(default, 1)], [0, 0, 1, 2, 2]).MoveSeam(.5);
        await Assert.That(negative).Throws<InvalidOperationException>();
        Action unprojectable = () => new HomogeneousBSplineCurve(1,
            [new(new(double.MaxValue, 0, 0), .5), new(new(1, 1, 0), 1), new(new(double.MaxValue, 0, 0), .5)],
            [0, 0, 1, 2, 2]).MoveSeam(.5);
        await Assert.That(unprojectable).Throws<InvalidOperationException>();
        foreach (var bad in new[] { double.NaN, double.PositiveInfinity })
        {
            Action nonfinite = () => new HomogeneousBSplineCurve(1,
                [new(new(bad, 0, 0), .5), new(new(1, 1, 0), 1), new(new(bad, 0, 0), .5)], [0, 0, 1, 2, 2]);
            await Assert.That(nonfinite).Throws<ArgumentException>();
        }
        await Assert.That(rust["errors"].SequenceEqual(new double[] { 1, 2, 2, 2, 2, 2, 2, 2 })).IsTrue();
    }

    [Test]
    public async Task Should_use_wrapped_closed_edges_for_exact_trims_round_trip_measurement_and_mesh()
    {
        const double start = 3.25;
        const double end = 4.75;
        var angleStart = ConicSplineForm.AngleAtParameter(start);
        var angleEnd = ConicSplineForm.AngleAtParameter(end);
        var outer = new Circle3d(default, 2);
        var inner = new Circle3d(default, 1);
        Point3d[] points = [outer.Evaluate(angleStart), outer.Evaluate(angleEnd), inner.Evaluate(angleEnd), inner.Evaluate(angleStart)];
        var outerEdge = WrappedCircle(2, 0, 1);
        var innerEdge = WrappedCircle(1, 3, 2);
        await Assert.That(ReferenceEquals(outerEdge, BrepConverter.WithClosedSplineEdgeForm(outerEdge))).IsTrue();
        Action beyondOneTurn = () => BrepConverter.WithClosedSplineEdgeForm(outerEdge with { End = start + 8 });
        await Assert.That(beyondOneTurn).Throws<ArgumentException>();
        EdgeRecord[] edges =
        [
            outerEdge, new(new SegmentRecord(At(points[1]), At(points[2])), 0, 1, 1, 2, false, null),
            innerEdge, new(new SegmentRecord(At(points[0]), At(points[3])), 0, 1, 0, 3, false, null),
        ];
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        ParameterLoopUse[] uses = [new(0), new(1), new(2, true), new(3, true)];
        if (!BrepConverter.TryRecoverExactParameterLoop(plane, edges, uses, out var loop, faceDomain: new(-2, -2, 2, 2)))
            throw new InvalidOperationException("The wrapped arcs should yield exact planar trims.");
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. points.Select(point => new VertexRecord(At(point), null))],
            [.. edges], [loop], [FaceRecord.FromPlane(new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)), new(-2, -2, 2, 2), [0])],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Assert.That(body.GetSurfaceArea(relativeTolerance: 1e-10)).IsEqualTo(1.5 * (angleEnd - angleStart)).Within(1e-7);
        var mesh = BrepTessellator.TessellateAll(record, 64);
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(10);
        await Assert.That(mesh.Vertices.All(point => point.Z == 0)).IsTrue();

        EdgeRecord WrappedCircle(double radius, int a, int b)
        {
            var definition = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), radius);
            var support = BrepConverter.WithAnalyticEdgeForm(new(definition, 0, Math.Tau, a, a, false, null));
            var wrapped = support with { Start = start, End = end, StartVertex = a, EndVertex = b };
            var result = BrepConverter.WithClosedSplineEdgeForm(wrapped);
            if (result != wrapped with { Curve = result.Curve } || result.Curve is not HomogeneousSplineCurveRecord)
                throw new InvalidOperationException("Moving the supporting seam must preserve the edge and its analytic label.");
            return result;
        }
    }

    private static HomogeneousBSplineCurve Rounded(Point3d point, double weight, Point3d? end = null) =>
        new(2, [new(new(point.X * weight, point.Y * weight, point.Z * weight), weight), new(new(3, 6, 0), 3),
            new(new(4, 0, 0), 2), new(new(1, -2, 0), 1), new(AsVector(end ?? point), 1)], QuadraticKnots);

    private static async Task CompareRust(string name, ICurve3d rotated, double[] native)
    {
        var (degree, knots) = rotated switch
        {
            HomogeneousBSplineCurve rational => (rational.Degree, rational.Knots.ToArray()),
            BSplineCurve spline => (spline.Degree, spline.Knots.ToArray()),
            _ => throw new NotSupportedException(),
        };
        await Assert.That(degree).IsEqualTo((int)native[0]).Because(name);
        await Assert.That(rotated.DomainStart).IsEqualTo(native[1]).Because(name);
        await Assert.That(rotated.DomainEnd).IsEqualTo(native[2]).Because(name);
        await Assert.That(knots.SequenceEqual(native.AsSpan(4, (int)native[3]).ToArray())).IsTrue().Because(name);
        await CompareSamples(name, rotated, native, 4 + knots.Length);
    }

    private static async Task CompareSamples(string name, ICurve3d curve, double[] native, int start)
    {
        await Assert.That(native.Length - start).IsEqualTo(17 * 7).Because(name);
        for (var i = start; i < native.Length; i += 7)
        {
            var t = native[i];
            var jet = curve.EvaluateJet(t, t == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
            var point = jet.Position;
            var derivative = jet.FirstDerivative;
            double[] actual = [point.X, point.Y, point.Z, derivative.X, derivative.Y, derivative.Z];
            for (var j = 0; j < actual.Length; j++)
                await GeometryAssert.Close(actual[j], native[i + j + 1], $"{name}, t={t:R}, coordinate {j}");
        }
    }

    private static void AssertMapped(ICurve3d source, ICurve3d rotated, double start, int samples = 16)
    {
        var period = source.DomainEnd - source.DomainStart;
        for (var i = 0; i <= samples; i++)
        {
            var atEnd = i == samples;
            var t = atEnd ? rotated.DomainEnd : start + period * i / samples;
            var mapped = atEnd ? start : t < source.DomainEnd ? t : t - period;
            var side = atEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            CompareMappedJet(source, mapped, rotated, t, side);
        }
        CompareMappedJet(source, source.DomainEnd, rotated, source.DomainEnd, SplineKnotSide.Left);
        CompareMappedJet(source, source.DomainStart, rotated, source.DomainEnd, SplineKnotSide.Right);
    }

    private static void CompareMappedJet(ICurve3d source, double mapped, ICurve3d rotated, double t, SplineKnotSide side)
    {
        var actual = rotated.EvaluateJet(t, side);
        var expected = source.EvaluateJet(mapped, side);
        var pointError = Distance(AsVector(actual.Position), AsVector(expected.Position));
        var derivativeError = Distance(actual.FirstDerivative, expected.FirstDerivative);
        var scale = Math.Max(1, Math.Max(Distance(AsVector(expected.Position), default), Distance(expected.FirstDerivative, default)));
        if (!(Math.Max(pointError, derivativeError) <= 2e-12 * scale))
            throw new InvalidOperationException($"The mapped jet differs at {t:R} ({side}, source {mapped:R}). Point error {pointError:R}, derivative error {derivativeError:R}.");
    }

    private static Coordinate3 At(Point3d point) => new(point.X, point.Y, point.Z);
    private static Vector3d AsVector(Point3d point) => new(point.X, point.Y, point.Z);
    private static double Distance(Vector3d a, Vector3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
    private static double RoundingGap(double coordinate) => Math.Abs(coordinate) * (Math.BitIncrement(1d) - 1) * 64;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("restarted_splines", "TEDTOOLKIT_RESTARTED_SPLINES_SOLIDCORE_REFERENCE");
}
