using System.Text.Json;
using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.SurfaceConverterTests;

internal sealed class SurfaceRoundTripTests
{
    /// <summary>Verifies the SolidCore surface rows retain their defining data, parameter order, and evaluable UV geometry.</summary>
    [Test]
    public async Task Should_preserve_surface_geometry_and_record_kind()
    {
        var rust = await SolidCoreReference.ReadObservations("surface_record", "TEDTOOLKIT_SURFACE_RECORD_SOLIDCORE_REFERENCE");
        var placed = new FrameRecord(new(1.5, -2.25, 3.125), new(.6, .8, 0), new(0, 0, 1));
        var line = new SegmentRecord(new(2, 0, 0), new(3, 0, 1));
        ImmutableArray<double> placement = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16];
        (string Name, SurfaceRecord Record, Type KernelType)[] cases =
        [
            ("plane", new PlaneSurfaceRecord(new(0, 1, 2), new(1, 0, 0), new(0, 1, 0)), typeof(PlanarSurface3d)),
            ("through-points", new PlaneThroughPointsRecord(new(0, 0, 0), new(4, 0, 0), new(0, 5, 0)), typeof(PlanarSurface3d)),
            ("cylinder", new CylinderSurfaceRecord(placed, 2), typeof(CylinderSurface3d)),
            ("cone", new ConeSurfaceRecord(placed, 2, .3), typeof(ConeSurface3d)),
            ("sphere", new SphereSurfaceRecord(placed, 2), typeof(SphereSurface3d)),
            ("torus", new TorusSurfaceRecord(placed, 5, 1, .5), typeof(TorusSurface3d)),
            ("spline", new SplineSurfaceRecord(1, 1,
                [new(0, 0, 0), new(0, 1, .1), new(0, 2, .3), new(1, 0, .5), new(1, 1, .7), new(1, 2, 1.1)],
                [0, 0, 1, 1], [-1, -1, 0, 2, 2], []), typeof(BSplineSurface)),
            ("rational", new HomogeneousSplineSurfaceRecord(1, 1,
                [new(new(0, 0, 0), 1), new(new(0, .5, .25), .5), new(new(0, 2, .3), 1),
                    new(new(2, 0, 1), 2), new(new(1, 1, .7), 1), new(new(.75, 1.5, .5), .75)],
                [0, 0, 1, 1], [-1, -1, 0, 2, 2]), typeof(HomogeneousBSplineSurface)),
            ("revolution-angle-first", new PlacedRevolutionSurfaceRecord(line, new(.5, 0, 0), new(0, 0, 1), placement, false),
                typeof(PlacedRevolutionSurface3d)),
            ("revolution-profile-first", new PlacedRevolutionSurfaceRecord(line, default, new(1, 0, 0), placement, true),
                typeof(PlacedRevolutionSurface3d)),
        ];

        foreach (var item in cases)
        {
            var serialized = JsonSerializer.Serialize(item.Record);
            var surface = SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(serialized)!);
            await Assert.That(surface.GetType()).IsEqualTo(item.KernelType);
            await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(surface))).IsEqualTo(serialized);
            await Assert.That(rust[$"{item.Name}-round-trip"].Single()).IsEqualTo(1);
            for (var i = 0; i < 5; i++)
            {
                var key = $"{item.Name}-{i}";
                var sample = rust[key];
                var (u, v) = (sample[0], sample[1]);
                var (point, du, dv) = surface.EvaluateWithDerivatives(u, v);
                await Assert.That(surface.Evaluate(u, v)).IsEqualTo(point);
                double[] actual = [u, v, point.X, point.Y, point.Z, du.X, du.Y, du.Z, dv.X, dv.Y, dv.Z];
                for (var component = 0; component < actual.Length; component++)
                {
                    await GeometryAssert.Close(actual[component], sample[component], $"SolidCore {key}, component {component}");
                }
            }
        }

        SurfaceRecord ball = new BallPatchSurfaceRecord(new(1, 2, 3), 2);
        var serializedBall = JsonSerializer.Serialize(ball);
        var ballRecord = (BallPatchSurfaceRecord)JsonSerializer.Deserialize<SurfaceRecord>(serializedBall)!;
        var ballPatch = SurfaceConverter.ToBallPatch(ballRecord);
        await Assert.That(ballPatch.Center).IsEqualTo(new Point3d(1, 2, 3));
        await Assert.That(ballPatch.Radius).IsEqualTo(2);
        await Assert.That(JsonSerializer.Serialize<SurfaceRecord>(SurfaceConverter.ToRecord(ballPatch))).IsEqualTo(serializedBall);
        await Assert.That(rust["ball-patch-round-trip"].Single()).IsEqualTo(1);

        // Skew UV axes are preserved, and plane parameters may lie outside the unit square.
        var skew = new PlanarSurface3d(new(0, 1, 0), new(2, 0, 0), new(1, 3, 4));
        await Assert.That(skew.Evaluate(-2, 3)).IsEqualTo(new Point3d(-1, 10, 12));
        Func<PlanarSurface3d> collinear = () => new(new(0, 1, 0), new(2, 0, 0), new(-4, 0, 0));
        await Assert.That(collinear).Throws<ArgumentException>();

        var authored = new PlaneThroughPointsRecord(new(1e18, 0, 0), new(1, 4, 0), new(1e18, 0, 1));
        await Assert.That(SurfaceConverter.ToRecord(SurfaceConverter.ToKernel(authored))).IsEqualTo(authored);

        var cylinder = new CylinderSurface3d(Frame3d.Identity, 2);
        var (_, cylinderDu, cylinderDv) = cylinder.EvaluateWithDerivatives(0, -3);
        await Assert.That(cylinder.Evaluate(0, -3)).IsEqualTo(new Point3d(2, 0, -3));
        await Assert.That(cylinderDu).IsEqualTo(new Vector3d(0, 2, 0));
        await Assert.That(cylinderDv).IsEqualTo(new Vector3d(0, 0, 1));

        var reverseCone = new ConeSurface3d(Frame3d.Identity, 2, -.3);
        var apex = 2 / Math.Tan(.3);
        await GeometryAssert.Close(reverseCone.Evaluate(.37, apex).X, 0, "negative-angle cone apex");
        await Assert.That(reverseCone.Evaluate(0, apex + 1).X).IsLessThan(0);
        var phasedTorus = new TorusSurface3d(Frame3d.Identity, 5, 1, Math.PI / 2);
        var (top, _, tubeDerivative) = phasedTorus.EvaluateWithDerivatives(0, 0);
        await GeometryAssert.Close(top.X, 5, "torus top over tube center");
        await GeometryAssert.Close(top.Z, 1, "torus top height");
        await GeometryAssert.Close(tubeDerivative.X, -1, "torus top tube tangent");

        Func<ISurface3d> skewFrame = () => SurfaceConverter.ToKernel(new SphereSurfaceRecord(placed with { YAxis = placed.XAxis }, 2));
        await Assert.That(skewFrame).Throws<ArgumentException>();
        var roundedAxes = new CylinderSurfaceRecord(placed with { XAxis = new(1 + 1e-10, 0, 0) }, 2);
        var rounded = SurfaceConverter.ToKernel(roundedAxes);
        await Assert.That(SurfaceConverter.ToRecord(rounded)).IsEqualTo(roundedAxes);
        await Assert.That(rounded.EvaluateWithDerivatives(0, 0).DerivativeV.Y).IsEqualTo(-roundedAxes.Frame.XAxis.X);

        var zeroWeightRecord = new HomogeneousSplineSurfaceRecord(1, 1,
            [new(new(0, 0, 0), 1), new(new(0, 1, 0), 0), new(new(2, 0, 0), 1), new(new(2, 2, 2), 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var zeroWeightSurface = (HomogeneousBSplineSurface)SurfaceConverter.ToKernel(zeroWeightRecord);
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(zeroWeightSurface)))
            .IsEqualTo(JsonSerializer.Serialize<SurfaceRecord>(zeroWeightRecord));
        await Assert.That(zeroWeightSurface.EvaluateHomogeneous(0, 1)).IsEqualTo(new HomogeneousPoint3d(new(0, 1, 0), 0));
        Func<Point3d> pole = () => zeroWeightSurface.Evaluate(0, 1);
        await Assert.That(pole).Throws<ArithmeticException>();
        var midpoint = zeroWeightSurface.Evaluate(.5, .5);
        await GeometryAssert.Close(midpoint.X, 4d / 3, "midpoint with a zero-weight control");
        await GeometryAssert.Close(midpoint.Y, 1, "the zero-weight control retains its numerator");

        var signed = new HomogeneousBSplineSurface(1, 0,
            [new(new(0, 0, 0), 1), new(new(-2, 0, 0), -1)], [0, 0, 1, 1], [0, 1]);
        await Assert.That(signed.Evaluate(.75, 0)).IsEqualTo(new Point3d(3, 0, 0));
        await Assert.That(signed.EvaluateHomogeneous(.5, 0).Weight).IsEqualTo(0);
        var signedJet = signed.EvaluateJet(.75, 0);
        await Assert.That(signedJet.DerivativeU).IsEqualTo(new Vector3d(-8, 0, 0));
        await Assert.That(signedJet.DerivativeUU).IsEqualTo(new Vector3d(64, 0, 0));

        var tiny = double.Epsilon;
        var subnormalControls = new HomogeneousBSplineSurface(1, 1,
            [new(default, tiny), new(new(0, tiny, 0), tiny), new(new(tiny, 0, 0), tiny), new(new(tiny, tiny, 0), tiny)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var (projected, partialU, partialV) = subnormalControls.EvaluateWithDerivatives(.5, .25);
        await Assert.That(projected).IsEqualTo(new Point3d(.5, .25, 0));
        await Assert.That(partialU).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(partialV).IsEqualTo(new Vector3d(0, 1, 0));
        var saddle = new HomogeneousBSplineSurface(1, 1,
            [new(default, tiny), new(new(0, tiny, 0), tiny), new(new(tiny, 0, 0), tiny), new(new(tiny, tiny, tiny), tiny)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var saddleJet = saddle.EvaluateJet(.5, .25);
        await Assert.That(saddleJet.DerivativeUV).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(saddleJet.DerivativeUU).IsEqualTo(default(Vector3d));
        await Assert.That(saddleJet.DerivativeVV).IsEqualTo(default(Vector3d));

        await AssertPlacedRevolutionInvariants();
    }

    private static async Task AssertPlacedRevolutionInvariants()
    {
        var profile = new BSplineCurve(1, [new(2, 0, 0), new(3, 0, 1), new(2, 0, 0)], [0, 0, 1, 2, 2]);
        var closed = new PlacedRevolutionSurface3d(profile, default, new(0, 0, 2), Transform3d.Identity);
        await Assert.That(closed.ProfilePeriod).IsEqualTo(2d);
        await Assert.That(closed.Evaluate(.37, 4.25)).IsEqualTo(closed.Evaluate(.37, .25));
        await Assert.That(closed.Evaluate(.37, -3.75)).IsEqualTo(closed.Evaluate(.37, .25));
        await Assert.That(closed.EvaluateWithDerivatives(0, Math.BitIncrement(2)).DerivativeV).IsEqualTo(new Vector3d(-1, 0, -1));

        var line = new LineSegment3d(new(2, 0, 0), new(3, 0, 1));
        var open = new PlacedRevolutionSurface3d(line, default, new(0, 0, 2), Transform3d.Identity);
        var jet = open.EvaluateWithDerivatives(0, .25);
        await Assert.That(jet.Point).IsEqualTo(new Point3d(2.25, 0, .25));
        await Assert.That(jet.DerivativeU).IsEqualTo(new Vector3d(0, 2.25, 0));
        await Assert.That(jet.DerivativeV).IsEqualTo(new Vector3d(1, 0, 1));
        Func<Point3d> outside = () => open.Evaluate(0, 1.25);
        await Assert.That(outside).Throws<ArgumentOutOfRangeException>();
    }
}
