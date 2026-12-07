using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class CurveRoundTripTests
{
    /// <summary>Verifies all seven SolidCore curve rows retain their kind, fields, and parameterization after exchange.</summary>
    [Test]
    public async Task Should_round_trip_the_supported_curve_kinds()
    {
        var rust = await SolidCoreReference.ReadObservations("curve_record", "TEDTOOLKIT_CURVE_RECORD_SOLIDCORE_REFERENCE");
        var center = new Coordinate3(1.5, -2.25, 3.125);
        var x = new Coordinate3(.6, .8, 0);
        var y = new Coordinate3(0, 0, 1);
        var lineStart = new Coordinate3(.1, .2, .3);
        var lineEnd = new Coordinate3(1, 2, 3);
        ImmutableArray<Coordinate3> points = [new(0, .5, 1), new(1, 1.5, 2), new(-1, .25, 7)];
        (string Name, CurveRecord Curve, Type KernelType, double End, Coordinate3 StartPoint, Coordinate3 EndPoint)[] cases =
        [
            ("line", new SegmentRecord(lineStart, lineEnd), typeof(LineSegment3d), 1, lineStart, lineEnd),
            ("circle", new CircleRecord(center, x, y, 2.5), typeof(Circle3d), Math.Tau, new(3, -.25, 3.125), new(3, -.25, 3.125)),
            ("ellipse", new EllipseRecord(center, x, y, 3, 1.25), typeof(Ellipse3d), Math.Tau, new(3.3, .15, 3.125), new(3.3, .15, 3.125)),
            ("polyline", new PolylineRecord(points), typeof(Polyline3d), 2, points[0], points[^1]),
            ("spline", new SplineCurveRecord(1, points, [0, 0, .5, 1, 1], []), typeof(BSplineCurve), 1, points[0], points[^1]),
            ("rational", new HomogeneousSplineCurveRecord(1, [new(points[0], 1), new(new(2, 3, 4), 2)], [0, 0, 1, 1]),
                typeof(HomogeneousBSplineCurve), 1, points[0], points[1]),
        ];

        foreach (var item in cases)
        {
            await Assert.That(rust[$"{item.Name}-round-trip"].Single()).IsEqualTo(1);
            var curve = await RoundTrip(item.Curve, item.End, item.StartPoint, item.EndPoint);
            await Assert.That(curve.GetType()).IsEqualTo(item.KernelType);
            for (var i = 0; i < 5; i++)
            {
                var key = $"{item.Name}-{i}";
                var native = rust[key];
                var jet = curve.EvaluateJet(native[0], SplineKnotSide.Right);
                double[] actual = [native[0], jet.Position.X, jet.Position.Y, jet.Position.Z,
                    jet.FirstDerivative.X, jet.FirstDerivative.Y, jet.FirstDerivative.Z];
                for (var component = 0; component < actual.Length; component++)
                {
                    await GeometryAssert.Close(actual[component], native[component], $"SolidCore {key}, component {component}");
                }
            }

            switch (curve)
            {
                case Ellipse3d ellipse:
                    await Assert.That(ellipse.Center).IsEqualTo(new Point3d(1.5, -2.25, 3.125));
                    await Assert.That(ellipse.XRadius).IsEqualTo(3);
                    await Assert.That(ellipse.YRadius).IsEqualTo(1.25);
                    await GeometryAssert.Close(ellipse.Evaluate(0).X, 3.3, "start on the major axis");
                    await GeometryAssert.Close(ellipse.Evaluate(Math.PI / 2).Z, 4.375, "first quadrant on the minor axis");
                    await GeometryAssert.Close(ellipse.Evaluate(Math.PI).X, -.3, "opposite end of the major axis");
                    break;
                case Polyline3d polyline:
                    var left = polyline.EvaluateJet(1, SplineKnotSide.Left);
                    var right = polyline.EvaluateJet(1, SplineKnotSide.Right);
                    await Assert.That(left.Position).IsEqualTo(new Point3d(1, 1.5, 2));
                    await Assert.That(right.Position).IsEqualTo(left.Position);
                    await Assert.That(left.FirstDerivative).IsEqualTo(new Vector3d(1, 1, 1));
                    await Assert.That(right.FirstDerivative).IsEqualTo(new Vector3d(-2, -1.25, 5));
                    await Assert.That(polyline.ToBSplineCurve().Evaluate(.25)).IsEqualTo(polyline.Evaluate(.25));
                    Point3d[] samples = polyline.Tessellate().Select(sample => sample.Point).ToArray();
                    await Assert.That(samples.AsSpan().SequenceEqual(polyline.Points)).IsTrue();
                    Func<Point3d> pastEnd = () => polyline.Evaluate(2.1);
                    await Assert.That(pastEnd).Throws<ArgumentOutOfRangeException>();
                    break;
                case HomogeneousBSplineCurve rational:
                    var homogeneous = rational.EvaluateHomogeneous(.5);
                    await Assert.That(homogeneous).IsEqualTo(new HomogeneousPoint3d(new(1, 1.75, 2.5), 1.5));
                    await GeometryAssert.Close(rational.Evaluate(.5).X, 2d / 3, "homogeneous projection");
                    break;
            }
        }

        // A finite homogeneous numerator at weight zero has no finite Cartesian control.
        var projective = new HomogeneousSplineCurveRecord(2,
            [new(new(0, 0, 0), 1), new(new(0, 1, 1), 0), new(new(2, 0, 0), 1)], [0, 0, 0, 1, 1, 1]);
        var projected = await RoundTrip(projective, 1, new(0, 0, 0), new(2, 0, 0));
        await Assert.That(projected.Evaluate(.5)).IsEqualTo(new Point3d(1, 1, 1));

        var constant = new HomogeneousSplineCurveRecord(0, [new(new(-2, -4, -6), -2)], [0, 1]);
        var constantCurve = await RoundTrip(constant, 1, new(1, 2, 3), new(1, 2, 3));
        await Assert.That(constantCurve.Evaluate(.5)).IsEqualTo(new Point3d(1, 2, 3));

        var firstSurface = new PlaneSurfaceRecord(new(0, 1, 2), new(1, 0, 0), new(0, 1, 0));
        var secondSurface = new SphereSurfaceRecord(new(center, x, y), 2);
        var intersection = new SurfaceIntersectionCurveRecord(firstSurface, secondSurface, new SegmentRecord(lineStart, lineEnd), 1e-6);
        var restored = await RoundTrip(intersection, 1, lineStart, lineEnd);
        await Assert.That(restored is SurfaceIntersectionCurve3d).IsTrue();
        await Assert.That(rust["surface-intersection-round-trip"].Single()).IsEqualTo(1);
    }

    private static async Task<ICurve3d> RoundTrip(CurveRecord curve, double end, Coordinate3 startPoint, Coordinate3 endPoint)
    {
        var closed = startPoint == endPoint;
        ImmutableArray<VertexRecord> vertices = closed ? [new(startPoint, null)] : [new(startPoint, null), new(endPoint, null)];
        var body = new BrepRecord(BrepRecord.CurrentVersion, vertices, [new(curve, 0, end, 0, closed ? 0 : 1, false, null)],
            [], [], [new([], [0])], [new(true, false, [new(0, false)])]);
        var serialized = JsonSerializer.Serialize(body);
        var imported = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(serialized)!);
        var edge = imported.GetEdge(new(0));
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(0, end));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(imported))).IsEqualTo(serialized);
        return edge.Curve;
    }
}
