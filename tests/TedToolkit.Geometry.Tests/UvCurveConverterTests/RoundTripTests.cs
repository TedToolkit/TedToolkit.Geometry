using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.UvCurveConverterTests;

internal sealed class RoundTripTests
{
    [Test]
    public async Task Should_preserve_the_parameterization_of_a_reversed_stitched_rational_trim()
    {
        var source = new HomogeneousBSplineCurve2d(2,
            [new(new(0, 0), 1), new(new(.5, 2), .4), new(new(2, 0), 1)], [2, 2, 2, 4, 4, 4]);
        var bounded = new BoundedUvCurve(source, new(2.25, 3.75));
        var clipped = new NormalizedCurveSpan(bounded, .125, .875);
        var reversed = new NormalizedCurveSpan(clipped, .8, .2);
        var record = (HomogeneousSplineCurve2dRecord)BrepConverter.WriteCurve(reversed);
        var restored = (ICurve3d)UvCurveConverter.ToKernel(record);
        await Assert.That((restored.DomainStart, restored.DomainEnd)).IsEqualTo((0d, 1d));
        foreach (var t in new[] { 0, .2, .5, .8, 1 })
        {
            var expected = reversed.EvaluateJet(t, SplineKnotSide.Right);
            var actual = restored.EvaluateJet(t, SplineKnotSide.Right);
            await Assert.That(actual.Position.OffsetFrom(expected.Position).Length).IsLessThan(1e-13);
            await Assert.That(actual.FirstDerivative.Subtract(expected.FirstDerivative).Length).IsLessThan(1e-12);
        }
    }

    /// <summary>Ports the SolidCore regression for exact conversion of pcurves, frames, and planes.</summary>
    [Test]
    public async Task Should_round_trip_planar_splines_frames_and_sketch_planes()
    {
        var rust = await SolidCoreReference.ReadObservations("uv_record", "TEDTOOLKIT_UV_RECORD_SOLIDCORE_REFERENCE");
        (string Name, UvCurveRecord Record, Type KernelType)[] curves =
        [
            ("uv-spline", new SplineCurve2dRecord(2, [new(0, .5), new(1, 2), new(3, -1)], [0, 0, 0, 1, 1, 1]),
                typeof(BSplineCurve2d)),
            ("uv-rational", new HomogeneousSplineCurve2dRecord(2,
                [new(new(1, 0), 1), new(new(.5, .25), .5), new(new(0, 1), 1)], [0, 0, 0, 1, 1, 1]),
                typeof(HomogeneousBSplineCurve2d)),
        ];
        foreach (var item in curves)
        {
            var serialized = JsonSerializer.Serialize(item.Record);
            var curve = UvCurveConverter.ToKernel(JsonSerializer.Deserialize<UvCurveRecord>(serialized)!);
            await Assert.That(curve.GetType()).IsEqualTo(item.KernelType);
            await Assert.That(JsonSerializer.Serialize(UvCurveConverter.ToRecord(curve))).IsEqualTo(serialized);
            await Assert.That(rust[$"{item.Name}-round-trip"].Single()).IsEqualTo(1);
            for (var i = 0; i < 5; i++)
            {
                var key = $"{item.Name}-{i}";
                var reference = rust[key];
                var (point, derivative) = curve.EvaluateWithDerivative(reference[0]);
                double[] actual = [reference[0], point.X, point.Y, derivative.X, derivative.Y];
                await Assert.That(curve.Evaluate(reference[0])).IsEqualTo(point);
                for (var component = 0; component < actual.Length; component++)
                {
                    await GeometryAssert.Close(actual[component], reference[component], $"{key} SolidCore component {component}");
                }
            }
        }

        var frameRecord = new FrameRecord(new(1.5, -2.25, 3.125), new(.6, .8, 0), new(0, 0, 1));
        var frame = FrameConverter.ToKernel(frameRecord);
        await Assert.That(FrameConverter.ToRecord(frame)).IsEqualTo(frameRecord);
        await AssertFrame(frame, rust["frame"]);
        var planeRecord = new SketchPlaneRecord(new(1, 2, 3), new(0, 1, 0), new(0, 0, 1));
        var plane = FrameConverter.ToKernel(planeRecord);
        await Assert.That(FrameConverter.ToSketchPlaneRecord(plane)).IsEqualTo(planeRecord);
        await AssertFrame(plane, rust["plane"]);
        await Assert.That(plane.EvaluatePlane(new(.25, .75))).IsEqualTo(new Point3d(1, 2.25, 3.75));

        var polynomial = UvCurveConverter.ToKernel(curves[0].Record);
        await Assert.That(polynomial.Evaluate(.5)).IsEqualTo(new Point2d(1.25, .875));
        await Assert.That(polynomial.EvaluateWithDerivative(.5).Derivative).IsEqualTo(new Vector2d(3, -1.5));
        var rational = UvCurveConverter.ToKernel(curves[1].Record);
        await GeometryAssert.Close(rational.Evaluate(.5).X, 2d / 3, "rational midpoint");
        await GeometryAssert.Close(rational.EvaluateWithDerivative(.5).Derivative.Y, 4d / 3, "rational midpoint V derivative");
    }

    /// <summary>Verifies that a planar record retains signed weights and represents an evaluation pole.</summary>
    [Test]
    public async Task Should_preserve_the_weight_and_numerator_at_a_projection_pole()
    {
        UvCurveRecord record = new HomogeneousSplineCurve2dRecord(1, [new(default, 1), new(new(2, 4), -1)], [0, 0, 1, 1]);
        var serialized = JsonSerializer.Serialize(record);
        var curve = (HomogeneousBSplineCurve2d)UvCurveConverter.ToKernel(JsonSerializer.Deserialize<UvCurveRecord>(serialized)!);
        await Assert.That(JsonSerializer.Serialize(UvCurveConverter.ToRecord(curve))).IsEqualTo(serialized);
        await Assert.That(curve.Evaluate(.25)).IsEqualTo(new Point2d(1, 2));
        await Assert.That(curve.EvaluateHomogeneous(.5)).IsEqualTo(new HomogeneousPoint2d(new(1, 2), 0));
        Func<Point2d> atPole = () => curve.Evaluate(.5);
        await Assert.That(atPole).Throws<ArithmeticException>();

        var constant = new BSplineCurve2d(0, [new(3, 4)], [-1, 2]);
        await Assert.That(constant.EvaluateWithDerivative(1)).IsEqualTo((new Point2d(3, 4), default(Vector2d)));
    }

    private static async Task AssertFrame(Frame3d frame, double[] reference)
    {
        double[] actual = [frame.Origin.X, frame.Origin.Y, frame.Origin.Z, frame.XAxis.X, frame.XAxis.Y, frame.XAxis.Z,
            frame.YAxis.X, frame.YAxis.Y, frame.YAxis.Z];
        await Assert.That(actual.AsSpan().SequenceEqual(reference)).IsTrue();
    }
}
