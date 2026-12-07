using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class LegacySurfaceTests
{
    /// <summary>Writes the typed analytic definition and compares both charts with the pinned native reader.</summary>
    [Test]
    [Arguments("planar", LegacyDatabaseEncoding.Ascii, 36)]
    [Arguments("spatial", LegacyDatabaseEncoding.BinaryBigEndian, 36)]
    [Arguments("cylinder", LegacyDatabaseEncoding.BinaryLittleEndian, 36)]
    [Arguments("frustum", LegacyDatabaseEncoding.Ascii, 36)]
    [Arguments("reversed-cone", LegacyDatabaseEncoding.BinaryBigEndian, 36)]
    [Arguments("sphere", LegacyDatabaseEncoding.BinaryLittleEndian, 36)]
    [Arguments("torus", LegacyDatabaseEncoding.BinaryLittleEndian, 32)]
    public async Task Should_write_an_authored_revolution(string kind, LegacyDatabaseEncoding encoding, int version)
    {
        Frame3d.TryCreate(new(1, -2, 3), new(0, 1, 0), new(0, 0, 1), out var frame);
        var (source, expectedKind) = kind switch
        {
            "cylinder" => (SurfaceOfRevolution3d.CreateCylinder(frame, 2.5).WithStepDomain(new(300, -2, 437, 4)),
                LegacyRevolutionKind.Cylinder),
            "frustum" => (SurfaceOfRevolution3d.CreateCone(frame, 3, 1, 5).WithStepDomain(new(25, .3, 220, 4)),
                LegacyRevolutionKind.Cone),
            "reversed-cone" => (SurfaceOfRevolution3d.CreateCone(frame, 2, 10, reverseSplineV: true), LegacyRevolutionKind.Cone),
            "sphere" => (SurfaceOfRevolution3d.CreateSphere(frame, 2.75).WithStepDomain(new(-30, -90, 230, 90)),
                LegacyRevolutionKind.Sphere),
            "torus" => (SurfaceOfRevolution3d.CreateTorus(frame, 4.2, 1.45).WithStepDomain(new(0, 280, 360, 484)),
                LegacyRevolutionKind.Torus),
            _ => (CreateSplineRevolution(frame, kind == "planar"), LegacyRevolutionKind.Revolution),
        };
        var revision = (ulong)version;
        var bytes = LegacySurfaceWriter.Write(source, revision, encoding);
        var (read, splineDomain, used) = LegacySurfaceReader.Read(bytes, revision, encoding);
        var surface = (LegacyRevolutionSurface)read;
        await Assert.That(used).IsEqualTo(bytes.Length);
        await Assert.That(surface.Kind).IsEqualTo(expectedKind);
        await Assert.That(surface.StepDomain).IsEqualTo(source.StepDomain);
        await Assert.That(surface.HasPlanarGenerator).IsEqualTo(kind != "spatial");
        await Assert.That(surface.IsInsideOut).IsEqualTo(kind == "reversed-cone");
        await Assert.That(surface.SweepConversion.IsInitialized).IsTrue();
        await Assert.That(splineDomain).IsEqualTo(source.SplineDomain);
        if (version > 32)
            await Assert.That(surface.SplineForm).IsEqualTo(4);

        var stepDomain = source.StepDomain;
        Point2d[] points = kind == "reversed-cone" ? [new(20, -4), new(103, 0), new(288, 4)] :
            [stepDomain.Evaluate(0, 0), stepDomain.Evaluate(.23, .31), stepDomain.Evaluate(.72, .63), stepDomain.Evaluate(1, 1)];
        var splineParameters = new double[2 * points.Length];
        var stepParameters = new double[2 * points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var step = points[i];
            var fromSource = source.ConvertStepToSpline(step.X, step.Y);
            await Assert.That(surface.TryToSplineParameters(step, out var fromArchive)).IsTrue();
            await Assert.That(fromArchive.DistanceTo(fromSource)).IsEqualTo(0).Within(5e-9);
            await Assert.That(surface.TryToStepParameters(fromSource, out var roundTrip)).IsTrue();
            await Assert.That(roundTrip.DistanceTo(step)).IsEqualTo(0).Within(5e-9);
            await Close(surface.Evaluate(fromSource.X, fromSource.Y).OffsetFrom(source.EvaluateStep(step.X, step.Y)));

            var partials = new Vector3d[5];
            var expected = source.EvaluateStepDerivatives(step.X, step.Y, 2, partials);
            var actual = surface.EvaluateStep(step.X, step.Y);
            await Close(actual.Position.OffsetFrom(expected));
            await Close(actual.DerivativeV.Subtract(partials[0]));
            await Close(actual.DerivativeVV.Subtract(partials[1]));
            await Close(actual.DerivativeU.Subtract(partials[2]));
            await Close(actual.DerivativeUV.Subtract(partials[3]));
            await Close(actual.DerivativeUU.Subtract(partials[4]));
            splineParameters[2 * i] = fromSource.X;
            splineParameters[2 * i + 1] = fromSource.Y;
            stepParameters[2 * i] = step.X;
            stepParameters[2 * i + 1] = step.Y;
        }

        // The unbounded cone's spline interpolates a million-unit control net even at small heights.
        var jetTolerance = kind == "reversed-cone" ? 16 * Math.ScaleB(1, -52) * stepDomain.V.MaximumMagnitude : 5e-11;
        await CompareSurfaceNativeWhenAvailable(surface, splineDomain, bytes, revision, encoding, jets: true, splineParameters, jetTolerance);
        var wrapper = new LegacyStepSurface(surface, splineDomain);
        var wrapped = LegacySurfaceWriter.Write(wrapper, revision, encoding);
        await CompareSurfaceNativeWhenAvailable(wrapper, stepDomain, wrapped, revision, encoding, jets: true, stepParameters);
        await CompareSurfaceChartsNativeWhenAvailable(bytes, revision, encoding, splineDomain, stepParameters, splineParameters);
    }

    private static SurfaceOfRevolution3d CreateSplineRevolution(Frame3d frame, bool planar)
    {
        var profile = new BSplineCurve(3,
            [frame.ToWorld(new Point3d(3, planar ? 0 : 1, -2)),
             frame.ToWorld(new Point3d(5, 0, -.5)),
             frame.ToWorld(new Point3d(2, planar ? 0 : -2, .5)),
             frame.ToWorld(new Point3d(4, 0, 2))],
            [2, 2, 2, 2, 5, 5, 5, 5], [1, .75, 1.5, 1]);
        return new SurfaceOfRevolution3d(frame, profile).WithStepDomain(new(-45, 2.2, 137, 4.8));
    }
}
