using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class LegacySurfaceTests
{
    /// <summary>Exports authored generators and checks the legacy charts against the pinned reader.</summary>
    [Test]
    [Arguments("line", LegacyDatabaseEncoding.BinaryLittleEndian, 32, true)]
    [Arguments("spline", LegacyDatabaseEncoding.Ascii, 36, false)]
    [Arguments("circle", LegacyDatabaseEncoding.BinaryLittleEndian, 36, false)]
    [Arguments("reversed-ellipse", LegacyDatabaseEncoding.BinaryBigEndian, 36, true)]
    [Arguments("parabola", LegacyDatabaseEncoding.Ascii, 36, true)]
    [Arguments("hyperbola", LegacyDatabaseEncoding.BinaryLittleEndian, 36, false)]
    public async Task Should_write_an_authored_extrusion(string kind, LegacyDatabaseEncoding encoding, int version, bool swapAxes)
    {
        Frame3d.TryCreate(new(1, -2, 3), new(0, 1, 0), new(0, 0, 1), out var frame);
        var (profile, profileDomain, conicKind) = MakeExtrusionCase(kind, frame);
        var direction = frame.ZAxis.Scale(2).Add(kind == "spline" ? frame.XAxis.Scale(.25) : default);
        var source = new LinearExtrusionSurface3d(profile, direction);
        var domain = new Bounds2d(profileDomain, new(-3, 1.5));
        var expected = source.ToMappedSplineForm(domain, swapAxes);
        var revision = (ulong)version;
        var bytes = LegacySurfaceWriter.Write(source, domain, revision, encoding, swapAxes);
        var (read, splineDomain, used) = LegacySurfaceReader.Read(bytes, revision, encoding);
        var extrusion = (LegacyExtrusionSurface)read;
        await Assert.That(used).IsEqualTo(bytes.Length);
        await Assert.That(splineDomain).IsEqualTo(expected.SplineDomain);
        await Assert.That(extrusion.Domain).IsEqualTo(splineDomain);
        await Assert.That(extrusion.SwapsSplineAxes).IsEqualTo(swapAxes);
        await Assert.That(extrusion.TranslationPerUnit).IsEqualTo(direction);
        var orientation = kind switch
        {
            "line" => ExtrusionGeneratorOrientation.Linear,
            "spline" => ExtrusionGeneratorOrientation.Oblique,
            _ => ExtrusionGeneratorOrientation.Perpendicular,
        };
        await Assert.That(extrusion.GeneratorOrientation).IsEqualTo(orientation);
        await Close(extrusion.Origin.OffsetFrom(profile.Evaluate(domain.Min.X)));
        if (version > 32)
            await Assert.That(extrusion.SplineForm).IsEqualTo(8);
        if (conicKind is { } conic)
            await Assert.That(((LegacyConicCurve)extrusion.Generator).Kind).IsEqualTo(conic);
        if (kind == "line")
            await Assert.That(extrusion.Generator is LegacyGeneratorLine).IsTrue();

        const double degreesPerRadian = 180 / Math.PI;
        var angularArc = profile is EllipticalArc3d arc ? arc : (EllipticalArc3d?)null;
        var stepScale = angularArc is { } arcDefinition ? arcDefinition.SweepRadians * degreesPerRadian :
            kind == "circle" ? degreesPerRadian : 1;
        var stepOffset = angularArc.GetValueOrDefault().StartAngleRadians * degreesPerRadian;
        double ToStep(double parameter) => stepOffset + parameter * stepScale;
        var stepDomain = new Bounds2d(new ParameterInterval(ToStep(domain.Min.X), ToStep(domain.Max.X)), domain.V);
        await Assert.That(extrusion.AnalyticDomain.Min.DistanceTo(stepDomain.Min)).IsEqualTo(0).Within(1e-12);
        await Assert.That(extrusion.AnalyticDomain.Max.DistanceTo(stepDomain.Max)).IsEqualTo(0).Within(1e-12);

        Point2d[] authored = [domain.Min, domain.Evaluate(.29, .37), domain.Evaluate(.68, .82), domain.Max];
        var stepPairs = new double[authored.Length * 2];
        var splinePairs = new double[authored.Length * 2];
        var mapPairs = new double[authored.Length * 2];
        for (var i = 0; i < authored.Length; i++)
        {
            var uv = authored[i];
            var stepUv = new Point2d(ToStep(uv.X), uv.Y);
            var exactSplineUv = expected.ToSplineParameters(uv);
            // The legacy hyperbola map preserves the coordinate, while its rational spline uses a different interior parameter.
            var legacySplineUv = kind == "hyperbola" ? uv : exactSplineUv;
            await Assert.That(extrusion.TryToSplineParameters(stepUv, out var converted)).IsTrue();
            await Assert.That(converted.DistanceTo(legacySplineUv)).IsEqualTo(0).Within(5e-9);
            await Assert.That(extrusion.TryToStepParameters(legacySplineUv, out var roundTrip)).IsTrue();
            await Assert.That(roundTrip.DistanceTo(stepUv)).IsEqualTo(0).Within(5e-9);
            var jet = source.EvaluateJet(uv.X, uv.Y);
            await Close(extrusion.Evaluate(exactSplineUv.X, exactSplineUv.Y).OffsetFrom(jet.Position));
            var archived = extrusion.EvaluateStep(stepUv.X, stepUv.Y);
            await Close(archived.Position.OffsetFrom(jet.Position));
            await Close(archived.DerivativeU.Subtract(jet.DerivativeU.Scale(1 / stepScale)));
            await Close(archived.DerivativeV.Subtract(jet.DerivativeV));
            await Close(archived.DerivativeUU.Subtract(jet.DerivativeUU.Scale(1 / (stepScale * stepScale))));
            await Close(archived.DerivativeUV);
            await Close(archived.DerivativeVV);
            stepPairs[2 * i] = stepUv.X;
            stepPairs[2 * i + 1] = stepUv.Y;
            splinePairs[2 * i] = exactSplineUv.X;
            splinePairs[2 * i + 1] = exactSplineUv.Y;
            mapPairs[2 * i] = legacySplineUv.X;
            mapPairs[2 * i + 1] = legacySplineUv.Y;
        }

        var wrapper = new LegacyStepSurface(extrusion, splineDomain);
        var wrapped = LegacySurfaceWriter.Write(wrapper, revision, encoding);
        await CompareSurfaceNativeWhenAvailable(extrusion, splineDomain, bytes, revision, encoding, jets: true, splinePairs);
        await CompareSurfaceNativeWhenAvailable(wrapper, extrusion.AnalyticDomain, wrapped, revision, encoding, jets: true, stepPairs);
        await CompareSurfaceChartsNativeWhenAvailable(bytes, revision, encoding, splineDomain, stepPairs, mapPairs);
    }

    /// <summary>Checks a transposed archive whose line and translation have different stored parameter units.</summary>
    [Test]
    public async Task Should_convert_a_rescaled_extrusion_chart()
    {
        var direction = new Vector3d(0, 0, 2);
        var source = new LinearExtrusionSurface3d(new Line3d(new(1, 2, 3), new(0, 3, 0)), direction);
        var stepDomain = new Bounds2d(2, -2, 5, 3);
        var splineDomain = new Bounds2d(8, -7, 18, -5);
        var spline = source.ToSplineForm(stepDomain).SwapUV().Reparameterize(splineDomain);
        var generatorSpline = new BSplineCurve(1, [source.Profile.Evaluate(2), source.Profile.Evaluate(5)], [-7, -7, -5, -5]);
        var line = new LegacyGeneratorLine(new(1, 2, 3), new(0, 1, 0), 3, stepDomain.U,
            generatorSpline, reversed: false, dimension: 3);
        var definition = new LegacyExtrusionSurface(new(1, 2, 3), direction, stepDomain, line, true,
            ExtrusionGeneratorOrientation.Linear, line.Origin, line.Axis, spline, splineDomain, splineForm: 8, splineKnotType: 1);
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryBigEndian;
        var bytes = LegacySurfaceWriter.Write(definition, 36, encoding);
        var (read, _, _) = LegacySurfaceReader.Read(bytes, 36, encoding);
        var extrusion = (LegacyExtrusionSurface)read;
        await Assert.That(extrusion.TryToSplineParameters(new(3.5, .5), out var converted)).IsTrue();
        await Assert.That(converted).IsEqualTo(new Point2d(13, -6));
        await Close(extrusion.Evaluate(converted.X, converted.Y).OffsetFrom(extrusion.EvaluateStep(3.5, .5).Position));
        await Assert.That(extrusion.TryToSplineParameters(new(3.5, 4), out var exterior)).IsTrue();
        await Assert.That(exterior).IsEqualTo(new Point2d(20, -6));
        await Assert.That(extrusion.TryToStepParameters(exterior, out var restored)).IsTrue();
        await Assert.That(restored).IsEqualTo(new Point2d(3.5, 4));
        await CompareSurfaceChartsNativeWhenAvailable(bytes, 36, encoding, splineDomain, [2, -2, 3.5, .5, 3.5, 4, 5, 3],
            [8, -7, 13, -6, 20, -6, 18, -5]);
    }

    private static (ICurve3d Profile, ParameterInterval Domain, LegacyConicKind? Conic) MakeExtrusionCase(string kind, Frame3d frame) =>
        kind switch
        {
            "line" => (new Line3d(new(1, -2, 3), new(0, 1.5, -.75)), new(-2, 4), null),
            "circle" => (new Circle3d(frame, 2), new(5.2, 7.1), LegacyConicKind.Circle),
            "reversed-ellipse" => (new EllipticalArc3d(new(frame, 2.5, 1.25), .9, -2.05), new(.15, .9), LegacyConicKind.Ellipse),
            "parabola" => (new Parabola3d(frame, .75, new(-2, 2)), new(-1.25, 1.6), LegacyConicKind.Parabola),
            "hyperbola" => (new Hyperbola3d(frame, 1.2, .8, new(-1, 2)), new(-.9, 1.6), LegacyConicKind.Hyperbola),
            _ => (new BSplineCurve(2, [new(1, 0, -1), new(1, 3, -2), new(1, 4, 1)], [2, 2, 2, 5, 5, 5], [1, .7, 1]),
                new(2.3, 4.6), null),
        };
}
