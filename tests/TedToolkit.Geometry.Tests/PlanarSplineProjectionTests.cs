using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarSplineProjectionTests
{
    /// <summary>Compares orientation, projected controls, and the complete line or point image to SolidCore.</summary>
    [Test]
    [Arguments("tilted")]
    [Arguments("linear")]
    [Arguments("linear-keep")]
    [Arguments("point")]
    [Arguments("flipped")]
    public async Task Should_project_the_portable_control_net_and_preserve_its_chart(string scenario)
    {
        var tilted = CreateFrame(new(3, -2, 1), new(1, 0, 0), new(0, .8, .6));
        var front = CreateFrame(default, new(1, 0, 0), new(0, 0, -1));
        var side = CreateFrame(default, new(0, 1, 0), new(0, 0, 1));
        var flipped = CreateFrame(new(1, 2, 3), new(1, 0, 0), new(0, -1, 0));
        var sourceFrame = scenario switch
        {
            "tilted" => tilted,
            "linear" or "linear-keep" => front,
            _ => Frame3d.Identity,
        };
        var target = scenario switch
        {
            "tilted" => Frame3d.Identity.Translate(new(1, 2, 3)),
            "point" => side,
            "flipped" => flipped,
            _ => Frame3d.Identity,
        };
        Coordinate2[] controls = [default, new(8, 2), new(-4, 3), new(2, -1)];
        if (scenario == "point")
            controls = Array.ConvertAll(controls, p => new Coordinate2(p.X, 0));
        UvCurveRecord source = scenario == "tilted"
            ? new HomogeneousSplineCurve2dRecord(3, [new(default, 1), new(new(16, 4), 2), new(new(-2, 1.5), .5), new(new(2, -1), 1)],
                [-1, -1, -1, -1, 2, 2, 2, 2])
            : new SplineCurve2dRecord(3, [.. controls], [-1, -1, -1, -1, 2, 2, 2, 2]);
        var native = (await CurvatureSampleReference.Read())[$"planar-spline-{scenario}"];
        var result = CurveOperations.ProjectControlSpline(source, sourceFrame, target, findLinearExtent: scenario != "linear-keep");
        var input = UvCurveConverter.ToKernel(source);
        var output = UvCurveConverter.ToKernel(result.Spline);
        var orientation = PlanarSplineOperations.GetProjectionOrientation(sourceFrame, target);
        await Assert.That(orientation).IsEqualTo(new PlaneProjectionOrientation(native[0] == 1, native[1] == 1, native[2] == 1));
        var portableOrientation = CurveOperations.GetProjectionOrientation(FrameConverter.ToSketchPlaneRecord(sourceFrame),
            FrameConverter.ToSketchPlaneRecord(target));
        await Assert.That(portableOrientation).IsEqualTo(
            new PlaneProjectionOrientationRecord(native[0] == 1, native[1] == 1, native[2] == 1));
        await Assert.That(output.DomainStart).IsEqualTo(-1d);
        await Assert.That(output.DomainEnd).IsEqualTo(2d);
        for (var i = 0; i < controls.Length; i++)
        {
            var control = result.Spline switch
            {
                SplineCurve2dRecord polynomial => new Point2d(polynomial.Controls[i].X, polynomial.Controls[i].Y),
                HomogeneousSplineCurve2dRecord rational => ReadControl(rational.Controls[i]),
                _ => throw new InvalidOperationException("Expected a planar spline."),
            };
            await Assert.That(control.DistanceTo(new(native[3 + i * 2], native[4 + i * 2]))).IsLessThan(2e-13);
        }
        var expectedExtent = (int)native[11];
        await Assert.That(result.LinearExtent.HasValue).IsEqualTo(expectedExtent != 0);
        if (result.LinearExtent is { } range)
        {
            await Assert.That(range.Start.DistanceTo(new(native[12], native[13]))).IsLessThan(7e-10);
            await Assert.That(range.End.DistanceTo(new(native[14], native[15]))).IsLessThan(7e-10);
            if (expectedExtent == 1)
            {
                await Assert.That(range.End.X).IsGreaterThan(2d);
                await Assert.That(range.End.X).IsLessThan(7d);
            }
            else
            {
                await Assert.That(range.Start).IsEqualTo(range.End);
            }
        }
        foreach (var t in new[] { -1d, -.37, .2, 1.43, 2d })
        {
            var expected = target.DropToPlane(sourceFrame.EvaluatePlane(input.Evaluate(t)));
            await Assert.That(output.Evaluate(t).DistanceTo(expected)).IsLessThan(2e-13);
        }
    }

    /// <summary>Checks the strict normal-cross threshold for parallel planes.</summary>
    [Test]
    public async Task Should_classify_parallel_planes_only_below_the_cross_product_limit()
    {
        const double limit = 1e-9;
        var at = SketchPlaneRecord.XY with { YAxis = new(0, 1, limit) };
        var below = at with { YAxis = new(0, 1, Math.BitDecrement(limit)) };

        await Assert.That(CurveOperations.GetProjectionOrientation(below, SketchPlaneRecord.XY).IsParallel).IsTrue();
        await Assert.That(CurveOperations.GetProjectionOrientation(at, SketchPlaneRecord.XY).IsParallel).IsFalse();

        // The pinned sum of squares and square root round to the threshold for these two nonzero components.
        var oblique = SketchPlaneRecord.XY with { XAxis = new(1, 0, 1e-13), YAxis = new(0, 1, 9.99999995e-10) };
        await Assert.That(CurveOperations.GetProjectionOrientation(SketchPlaneRecord.XY, oblique).IsParallel).IsFalse();
    }

    /// <summary>Checks the inclusive edge-on threshold and the effect of preserved in-plane axis lengths.</summary>
    [Test]
    public async Task Should_keep_the_authored_axis_scale_at_the_edge_on_limit()
    {
        var limit = Math.ScaleB(1, -46);
        var at = SketchPlaneRecord.XY with { YAxis = new(0, limit, 1) };
        var above = at with { YAxis = new(0, Math.BitIncrement(limit), 1) };
        var stretch = 1 + Math.ScaleB(1, -42);
        var stretched = at with { XAxis = new(stretch, 0, 0) };

        // The pinned dot product is 2^-46 at the limit and 2^-46 + 2^-88 after this accepted axis stretch.
        await Assert.That(FrameConverter.ToKernel(stretched).XAxis.X).IsEqualTo(stretch);
        await Assert.That(CurveOperations.GetProjectionOrientation(SketchPlaneRecord.XY, at))
            .IsEqualTo(new PlaneProjectionOrientationRecord(false, true, false));
        await Assert.That(CurveOperations.GetProjectionOrientation(SketchPlaneRecord.XY, above).IsEdgeOn).IsFalse();
        await Assert.That(CurveOperations.GetProjectionOrientation(SketchPlaneRecord.XY, stretched).IsEdgeOn).IsFalse();
    }

    /// <summary>Preserves the pinned field names and independent reversal flag for a roundoff-width projection.</summary>
    [Test]
    public async Task Should_round_trip_the_three_portable_orientation_fields()
    {
        var target = SketchPlaneRecord.XY with { YAxis = new(0, -Math.ScaleB(1, -46), 1) };
        var relation = CurveOperations.GetProjectionOrientation(SketchPlaneRecord.XY, target);
        var json = JsonSerializer.Serialize(relation);
        using var wire = JsonDocument.Parse(json);

        await Assert.That(wire.RootElement.EnumerateObject().Count()).IsEqualTo(3);
        await Assert.That(wire.RootElement.GetProperty("parallel").GetBoolean()).IsFalse();
        await Assert.That(wire.RootElement.GetProperty("edge_on").GetBoolean()).IsTrue();
        await Assert.That(wire.RootElement.GetProperty("flip").GetBoolean()).IsTrue();
        await Assert.That(JsonSerializer.Deserialize<PlaneProjectionOrientationRecord>(json)).IsEqualTo(relation);
    }

    /// <summary>Rejects invalid stored frames through the portable entry point.</summary>
    [Test]
    public async Task Should_refuse_an_invalid_source_or_target_sketch_plane()
    {
        var badAxes = SketchPlaneRecord.XY with { YAxis = new(1, 0, 0) };
        var badOrigin = SketchPlaneRecord.XY with { Origin = new(double.NaN, 0, 0) };

        await Assert.That(() => CurveOperations.GetProjectionOrientation(badAxes, SketchPlaneRecord.XY)).Throws<ArgumentException>();
        await Assert.That(() => CurveOperations.GetProjectionOrientation(SketchPlaneRecord.XY, badOrigin)).Throws<ArgumentException>();
    }

    /// <summary>Verifies that the spatial overload retains both weights and parameters.</summary>
    [Test]
    public async Task Should_project_spatial_rational_controls_without_refitting()
    {
        var spline = new BSplineCurve(2, [new(1, 3, 2), new(4, 5, 7), new(-1, 8, -4)], [2, 2, 2, 5, 5, 5], [1, 3, 2]);
        var target = CreateFrame(new(2, 1, -3), new(0, 0, 1), new(1, 0, 0));
        var projection = spline.ProjectOntoPlane(target);
        var projected = (HomogeneousBSplineCurve2d)projection.Spline;
        for (var i = 0; i < spline.Weights.Length; i++)
            await Assert.That(projected.ControlPoints[i].Weight).IsEqualTo(spline.Weights[i]);
        foreach (var t in new[] { 2d, 2.37, 3.18, 4.6, 5d })
            await Assert.That(projected.Evaluate(t).DistanceTo(target.DropToPlane(spline.Evaluate(t)))).IsLessThan(2e-13);
    }

    private static Point2d ReadControl(HomogeneousCoordinate2 p) => new(p.Numerator.X / p.Weight, p.Numerator.Y / p.Weight);

    private static Frame3d CreateFrame(Point3d origin, Vector3d x, Vector3d y) =>
        Frame3d.TryCreate(origin, x, y, out var result) ? result : throw new InvalidOperationException("Invalid test frame.");
}
