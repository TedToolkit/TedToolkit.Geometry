using System.Text;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class LegacySurfaceTests
{
    /// <summary>Replays Rust records and feeds the managed rewrite back to Rust.</summary>
    [Test]
    [Arguments("polynomial-ascii-v32")]
    [Arguments("positive-rational-le-v36")]
    [Arguments("unclamped-rational-be-v36")]
    [Arguments("signed-zero-be-v36")]
    [Arguments("plane-ascii-v36")]
    [Arguments("plane-cached-domain-be")]
    [Arguments("extrusion-ascii-v32")]
    [Arguments("extrusion-swapped-be-v36")]
    [Arguments("bounded-mixed-ascii")]
    [Arguments("bounded-nested-le")]
    [Arguments("power-polynomial-ascii")]
    [Arguments("power-rational-le")]
    [Arguments("power-degree-split-be")]
    [Arguments("offset-curved-ascii")]
    [Arguments("offset-extension-clamp-be")]
    [Arguments("offset-wrap-le")]
    [Arguments("offset-ruled-extension-le")]
    [Arguments("offset-nested-cancel-be")]
    [Arguments("offset-power-be")]
    [Arguments("offset-zero-break-be")]
    [Arguments("offset-positive-break-be")]
    [Arguments("step-extrusion-swapped-ascii")]
    [Arguments("step-bounded-extrusion-le")]
    [Arguments("step-plane-cached-be")]
    [Arguments("step-elliptic-extrusion-be")]
    [Arguments("revolution-swapped-ascii")]
    [Arguments("revolution-no-polar-be")]
    [Arguments("cylinder-inside-out-le")]
    [Arguments("cone-axial-be")]
    [Arguments("cone-unbounded-be")]
    [Arguments("sphere-inside-out-be")]
    [Arguments("sphere-poles-le")]
    [Arguments("torus-swapped-le-v32")]
    [Arguments("step-revolution-swapped-ascii")]
    [Arguments("step-cylinder-inside-out-le")]
    [Arguments("step-cone-axial-be")]
    [Arguments("step-cone-unbounded-be")]
    [Arguments("step-sphere-inside-out-be")]
    [Arguments("step-sphere-poles-le")]
    [Arguments("step-torus-swapped-le-v32")]
    public async Task Should_read_and_rewrite_native_surface_records(string name)
    {
        var reference = await ReadReference();
        var row = reference[name];
        var encoding = (LegacyDatabaseEncoding)row[0];
        var version = (ulong)row[1];
        await Assert.That(row[2]).IsEqualTo(1.0);
        var bytes = Bytes(reference, name);
        var domain = ReadBounds(row, 4);
        var (surface, actualDomain, used) = LegacySurfaceReader.Read([.. bytes, 0, 0], version, encoding);
        await Assert.That(used).IsEqualTo((int)row[3]);
        await Assert.That(used).IsEqualTo(bytes.Length);
        await Assert.That(actualDomain).IsEqualTo(domain);

        var jets = row[8] == 1;
        var stride = jets ? 14 : 5;
        var parameters = new double[2 * ((row.Length - 9) / stride)];
        for (int i = 9, j = 0; i < row.Length; i += stride)
        {
            parameters[j++] = row[i];
            parameters[j++] = row[i + 1];
            await CheckSample(surface, row[i], row[i + 1], row, i + 2, jets);
        }

        var output = LegacySurfaceWriter.Write(surface, version, encoding);
        var (restored, restoredDomain, restoredUsed) = LegacySurfaceReader.Read(output, version, encoding);
        await Assert.That(restoredUsed).IsEqualTo(output.Length);
        await Assert.That(restoredDomain).IsEqualTo(domain);
        for (var i = 9; i < row.Length; i += stride)
            await CheckSample(restored, row[i], row[i + 1], row, i + 2, jets);
        await CompareSurfaceNativeWhenAvailable(restored, domain, output, version, encoding, jets, parameters);
        await CheckStoredDefinitions(name, surface, restored);
        if (restored is LegacyRevolutionSurface revolution)
        {
            await CheckRevolutionDefinition(name, revolution);
            await CheckRevolutionCharts(revolution, reference[$"map-{name}"], reference[$"jet-{name}"]);
            if (name is "cone-unbounded-be" or "sphere-poles-le")
            {
                // The final row is the apex or a pole on a swapped chart.
                var index = row.Length - stride;
                var tangent = revolution.EvaluateWithDerivatives(row[index], row[index + 1]).DerivativeV;
                var expected = ReadVector(row, index + 11);
                await Assert.That(tangent.Subtract(expected).Length).IsEqualTo(0).Within(expected.Length * 1e-7);
            }
        }

        if (name == "signed-zero-be-v36")
        {
            var signed = (HomogeneousBSplineSurface)restored;
            await Assert.That(signed.ControlPoints[2]).IsEqualTo(new HomogeneousPoint3d(new(-.5, 0, 0), 0));
            var sample = signed.EvaluateWithDerivatives(3.5, -.75);
            const double step = 1e-5;
            var approximateU = signed.Evaluate(3.5 + step, -.75).OffsetFrom(signed.Evaluate(3.5 - step, -.75))
                .Scale(1 / (2 * step));
            var approximateV = signed.Evaluate(3.5, -.75 + step).OffsetFrom(signed.Evaluate(3.5, -.75 - step))
                .Scale(1 / (2 * step));
            await Assert.That(sample.DerivativeU.Subtract(approximateU).Length).IsEqualTo(0.0).Within(1e-8);
            await Assert.That(sample.DerivativeV.Subtract(approximateV).Length).IsEqualTo(0.0).Within(1e-8);
        }
    }

    /// <summary>Checks that an incomplete or unsupported surface is rejected before a control net is built.</summary>
    [Test]
    [Arguments("surface-truncated", false)]
    [Arguments("surface-oversized", false)]
    [Arguments("surface-unsupported", true)]
    [Arguments("bounded-oversized-be", false)]
    [Arguments("offset-extension-truncated-le", false)]
    public async Task Should_reject_invalid_surface_records(string name, bool unsupported)
    {
        var reference = await ReadReference();
        var row = reference[name];
        await Assert.That(row[2]).IsEqualTo(0.0);
        var bytes = Bytes(reference, name);
        var version = (ulong)row[1];
        var encoding = (LegacyDatabaseEncoding)row[0];
        if (unsupported)
            await Assert.That(() => LegacySurfaceReader.Read(bytes, version, encoding)).Throws<NotSupportedException>();
        else
            await Assert.That(() => LegacySurfaceReader.Read(bytes, version, encoding)).Throws<InvalidDataException>();
    }

    /// <summary>Preserves a trace with cached breaks or the authored coordinate and side of an isocurve.</summary>
    [Test]
    [Arguments("curve-on-surface-ascii")]
    [Arguments("iso-surface-be")]
    public async Task Should_read_and_rewrite_surface_associations(string name)
    {
        var reference = await ReadReference();
        var row = reference[name];
        var encoding = (LegacyDatabaseEncoding)row[0];
        var version = (ulong)row[1];
        var bytes = Bytes(reference, name);
        var (curve, used) = LegacyCurveReader.Read([.. bytes, 0, 0], version, encoding);
        await Assert.That(used).IsEqualTo((int)row[2]);
        await Assert.That(used).IsEqualTo(bytes.Length);
        if (name == "curve-on-surface-ascii")
        {
            var trace = (CurveOnSurface)curve;
            await Assert.That(trace.SurfaceDomain).IsEqualTo(new Bounds2d(2.6, -2, 4, .2));
            var subcurve = trace.Extract(new(2.125, 4.875));
            await Close(subcurve.Evaluate(2.25).OffsetFrom(trace.Evaluate(2.25)));
            var clipped = new CurveOnSurface(trace.Surface, trace.ParameterCurve, trace.SurfaceDomain);
            await Assert.That(() => LegacyCurveWriter.Write(clipped, version, encoding)).Throws<NotSupportedException>();
        }
        else
        {
            var iso = (SurfaceIsoCurve3d)curve;
            await Assert.That(iso.FixedAxis).IsEqualTo(SurfaceParameterAxis.U);
            await Assert.That(iso.FixedParameter).IsEqualTo(3.25);
            await Assert.That(iso.FixedSide).IsEqualTo(SplineKnotSide.Right);
        }

        var output = LegacyCurveWriter.Write(curve, version, encoding);
        var (restored, restoredUsed) = LegacyCurveReader.Read(output, version, encoding);
        await Assert.That(restoredUsed).IsEqualTo(output.Length);
        await Assert.That(restored.DomainStart).IsEqualTo(row[3]);
        await Assert.That(restored.DomainEnd).IsEqualTo(row[4]);
        var parameters = new double[(row.Length - 5) / 10];
        for (int i = 5, j = 0; i < row.Length; i += 10, j++)
        {
            parameters[j] = row[i];
            await CheckSample(curve, row[i], row, i + 1);
            await CheckSample(restored, row[i], row, i + 1);
        }
        var actual = await LegacyNativeProbe.Evaluate("legacy-curve-probe", output, version, (int)encoding, jets: true, parameters);
        if (actual is null)
            return;
        await Assert.That(actual.Length).IsEqualTo(3 + parameters.Length * 9);
        await Assert.That(actual[0]).IsEqualTo(output.Length);
        await Assert.That(actual[1]).IsEqualTo(row[3]);
        await Assert.That(actual[2]).IsEqualTo(row[4]);
        for (var i = 0; i < parameters.Length; i++)
            await CheckSample(restored, parameters[i], actual, 3 + i * 9);
    }

    /// <summary>Writes orthogonal planar axes directly and keeps a skew affine chart through an exact bilinear spline.</summary>
    [Test]
    [Arguments(false, 15011)]
    [Arguments(true, 15002)]
    public async Task Should_write_an_affine_plane_with_its_original_parameters(bool skew, int type)
    {
        var plane = new PlanarSurface3d(new(1, 2, -3), new(0, 2, 0), new(0, skew ? .25 : 0, -.5));
        var domain = new Bounds2d(2, -3, 5, 1);
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.Ascii;
        var bytes = LegacySurfaceWriter.Write(plane, domain, 36, encoding);
        await Assert.That(Encoding.ASCII.GetString(bytes).Split('\n', 2)[0]).Contains(type.ToString(System.Globalization.CultureInfo.InvariantCulture));
        var (restored, bounds, used) = LegacySurfaceReader.Read(bytes, 36, encoding);
        await Assert.That(used).IsEqualTo(bytes.Length);
        await Assert.That(bounds).IsEqualTo(domain);
        double[] points = [2, -3, 2.75, -1.75, 4, .5, 5, 1];
        for (var i = 0; i < points.Length; i += 2)
        {
            var sample = restored.EvaluateWithDerivatives(points[i], points[i + 1]);
            await Close(sample.Point.OffsetFrom(plane.Evaluate(points[i], points[i + 1])));
            await Close(sample.DerivativeU.Subtract(plane.AxisU));
            await Close(sample.DerivativeV.Subtract(plane.AxisV));
        }
        await CompareSurfaceNativeWhenAvailable(restored, domain, bytes, 36, encoding, jets: true, points);
    }

    /// <summary>Checks the power basis, quotient rule, singularity and an authored legacy export.</summary>
    [Test]
    public async Task Should_evaluate_and_export_an_authored_power_basis_surface()
    {
        HomogeneousPoint3d[] coefficients =
        [
            new(new(0, 2, 0), 1), new(new(1, 0, -1), -1),
            new(new(2, 0, 0), 1), new(new(0, 1, 0), 0),
        ];
        var source = new PowerBasisSurface3d(1, 1, coefficients);
        var sample = source.EvaluateWithDerivatives(2, 1);
        await Close(sample.Point.OffsetFrom(new(2.5, 2, -.5)));
        await Close(sample.DerivativeU.Subtract(new(-.25, -.5, .25)));
        await Close(sample.DerivativeV.Subtract(new(1.75, 2, -.75)));
        var jet = source.EvaluateJet(2, 1);
        await Close(jet.DerivativeUU.Subtract(new(.25, .5, -.25)));
        await Close(jet.DerivativeUV.Subtract(new(-1, -.75, .5)));
        await Close(jet.DerivativeVV.Subtract(new(1.75, 2, -.75)));
        await Assert.That(() => source.Evaluate(0, 1)).Throws<ArithmeticException>();

        var domain = new Bounds2d(-.25, -.5, 1, 1);
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryLittleEndian;
        await Assert.That(() => LegacySurfaceWriter.Write(source, domain, 32, encoding)).Throws<NotSupportedException>();
        var bytes = LegacySurfaceWriter.Write(source, domain, 36, encoding);
        var (restored, actualDomain, used) = LegacySurfaceReader.Read(bytes, 36, encoding);
        await Assert.That(actualDomain).IsEqualTo(domain);
        await Assert.That(used).IsEqualTo(bytes.Length);
        await Close(restored.Evaluate(2, 1).OffsetFrom(sample.Point));
        await CompareSurfaceNativeWhenAvailable(source, domain, bytes, 36, encoding, jets: true, [0, 0, 1, .75, 2, 1]);
    }

    /// <summary>Writes a newly authored UV curve and checks that its 2D definition remains usable after import.</summary>
    [Test]
    public async Task Should_write_a_curve_bounded_surface_with_authored_uv()
    {
        var domain = new Bounds2d(0, 0, 1, 1);
        var basis = new PlanarSurface3d(default, new(2, 0, 0), new(0, 3, 0)).CreatePatch(domain);
        var uv = new BSplineCurve2d(1, [new(.25, .25), new(.75, .75)], [2, 2, 5, 5]);
        var source = new CurveBoundedSurface3d(basis, [], [uv], implicitOuterBoundary: true);
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.BinaryBigEndian;
        var bytes = LegacySurfaceWriter.Write(source, 36, encoding);
        var (restored, actualDomain, used) = LegacySurfaceReader.Read(bytes, 36, encoding);
        await Assert.That(used).IsEqualTo(bytes.Length);
        await Assert.That(actualDomain).IsEqualTo(domain);
        var bounded = (CurveBoundedSurface3d)restored;
        await Assert.That(bounded.ImplicitOuterBoundary).IsTrue();
        await Assert.That(bounded.ParameterBoundaries.Single().Evaluate(3.5)).IsEqualTo(new Point2d(.5, .5));
        await CompareSurfaceNativeWhenAvailable(source, domain, bytes, 36, encoding, jets: true, [0, 0, .375, .5, 1, 1]);
    }

    /// <summary>Writes a managed spline offset and checks its signed normal, clamping and native readback.</summary>
    [Test]
    public async Task Should_write_a_managed_offset_with_its_basis_chart()
    {
        var domain = new Bounds2d(0, 0, 1, 1);
        var basis = new PlanarSurface3d(new(1, 2, 3), new(2, 0, 0), new(0, 3, 0)).CreatePatch(domain);
        var source = new OffsetSurface3d(basis, -.375);
        const LegacyDatabaseEncoding encoding = LegacyDatabaseEncoding.Ascii;
        var bytes = LegacySurfaceWriter.Write(source, 36, encoding);
        var (restored, actualDomain, used) = LegacySurfaceReader.Read(bytes, 36, encoding);
        await Assert.That(used).IsEqualTo(bytes.Length);
        await Assert.That(actualDomain).IsEqualTo(domain);
        var offset = (LegacyOffsetSurface)restored;
        await Assert.That(offset.AllowsExtension).IsFalse();
        await Close(offset.Evaluate(-.5, 1.5).OffsetFrom(new(1, 5, 2.625)));
        await CompareSurfaceNativeWhenAvailable(source, domain, bytes, 36, encoding, jets: true, [0, 0, .375, .5, 1, 1]);
    }

    /// <summary>Rejects an authored offset whose active bounds cannot be represented by the native offset's natural chart.</summary>
    [Test]
    public async Task Should_refuse_an_unclamped_managed_offset()
    {
        var basis = BSplineSurface.CreateUnclamped(2, 1,
            [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0), new(2, 0, 0), new(2, 1, 0)],
            [0, 1, 2, 5, 6, 7], [0, 0, 1, 1]);
        var source = new OffsetSurface3d(basis, .25);
        await Assert.That(() => LegacySurfaceWriter.Write(source, 36, LegacyDatabaseEncoding.BinaryBigEndian))
            .Throws<NotSupportedException>();
    }

    private static async Task CheckStoredDefinitions(string name, ISurface3d source, ISurface3d restored)
    {
        if (source is LegacyExtrusionSurface original)
        {
            var copy = (LegacyExtrusionSurface)restored;
            await Assert.That(copy.SwapsSplineAxes).IsEqualTo(name == "extrusion-swapped-be-v36");
            await Assert.That(copy.AnalyticDomain).IsEqualTo(new Bounds2d(2, -3, 5, 1));
            await Assert.That(copy.Origin).IsEqualTo(new Point3d(1, 2, 3));
            await Assert.That(copy.TranslationPerUnit).IsEqualTo(new Vector3d(.25, -.75, 2));
            await Assert.That(copy.GeneratorOrientation).IsEqualTo(ExtrusionGeneratorOrientation.Oblique);
            await Assert.That(copy.GeneratorPoint).IsEqualTo(original.GeneratorPoint);
            await Assert.That(copy.GeneratorDirection).IsEqualTo(original.GeneratorDirection);
            await Close(copy.Generator.Evaluate(5).OffsetFrom(new(4, 3, 3)));
        }
        else if (source is CurveBoundedSurface3d)
        {
            var bounded = (CurveBoundedSurface3d)restored;
            if (name == "bounded-nested-le")
            {
                await Assert.That(bounded.ImplicitOuterBoundary).IsTrue();
                await Assert.That(bounded.ParameterBoundaries.Count).IsEqualTo(0);
                var inner = (CurveBoundedSurface3d)bounded.BasisSurface;
                await Assert.That(inner.ImplicitOuterBoundary).IsTrue();
                await Assert.That(inner.SpatialBoundaries.Count).IsEqualTo(0);
                var uv = inner.ParameterBoundaries.Single();
                await Assert.That(uv.Evaluate(uv.DomainStart)).IsEqualTo(new Point2d(4.5, .5));
            }
            else
            {
                await Assert.That(bounded.ImplicitOuterBoundary).IsFalse();
                await Assert.That(bounded.ParameterBoundaries.Count).IsEqualTo(2);
                var spatial = bounded.SpatialBoundaries.Single();
                await Close(spatial.Evaluate(spatial.DomainStart).OffsetFrom(new(1, 2, 3)));
                var uv = bounded.ParameterBoundaries[0].EvaluateWithDerivative(.25);
                await Assert.That(uv.Point.OffsetFrom(new(3, -1.75)).Length).IsEqualTo(0.0).Within(5e-11);
                await Assert.That((uv.Derivative - new Vector2d(2, 3)).Length).IsEqualTo(0.0).Within(5e-11);
            }
        }
        else if (source is LegacyPowerBasisSurface)
        {
            var power = (LegacyPowerBasisSurface)restored;
            await Assert.That(power.Polynomial.DegreeU).IsEqualTo(name == "power-degree-split-be" ? 3 : 2);
            await Assert.That(power.DerivativeDegreeU).IsEqualTo(2);
            await Assert.That(power.Polynomial.IsRational).IsEqualTo(name != "power-polynomial-ascii");
        }
        else if (source is LegacyOffsetSurface originalOffset)
        {
            var offset = (LegacyOffsetSurface)restored;
            await Assert.That(offset.Distance).IsEqualTo(originalOffset.Distance);
            await Assert.That(offset.AllowsExtension).IsEqualTo(name is "offset-wrap-le" or "offset-ruled-extension-le");
            await Assert.That(offset.PeriodicU).IsEqualTo(name == "offset-wrap-le");
            await Assert.That(offset.PeriodicV).IsEqualTo(name == "offset-extension-clamp-be");
            await Assert.That(offset.ExtendedBasis is not null).IsEqualTo(name == "offset-extension-clamp-be");
            if (name == "offset-extension-clamp-be")
            {
                await Assert.That(offset.Domain).IsEqualTo(new Bounds2d(1, -4, 6, 2));
                await Close(offset.Evaluate(7, -5).OffsetFrom(new(6, -4, 6.65)));
            }
            if (name == "offset-nested-cancel-be")
            {
                var inner = (LegacyOffsetSurface)offset.Basis;
                await Assert.That(inner.ExtendedBasis is not null).IsTrue();
                await Assert.That(offset.Domain).IsEqualTo(new Bounds2d(1, -4, 6, 2));
                await Close(offset.Evaluate(5.5, 1.5).OffsetFrom(inner.Basis.Evaluate(5, 1)));
            }
            if (name == "offset-wrap-le")
                await Close(offset.Evaluate(8.75, -1).OffsetFrom(offset.Evaluate(2.75, -1)));
            if (name == "offset-ruled-extension-le")
                await Assert.That(offset.Domain).IsEqualTo(new Bounds2d(2, -3, 5, 1));
            if (name is "offset-zero-break-be" or "offset-positive-break-be")
            {
                var elevation = name == "offset-zero-break-be" ? 0 : .25;
                await Close(offset.Evaluate(.25, .25).OffsetFrom(new(.25, .25, elevation)));
                await Close(offset.Evaluate(.5, .25).OffsetFrom(new(1.5, .25, elevation)));
                await Close(offset.EvaluateWithDerivatives(.5, .25).Point.OffsetFrom(new(1.5, .25, elevation)));
            }
        }
        else if (source is LegacyStepSurface)
        {
            var step = (LegacyStepSurface)restored;
            if (step.Basis is LegacyRevolutionSurface revolution)
            {
                await Assert.That(step.Domain).IsEqualTo(revolution.StepDomain);
                await CheckRevolutionDefinition(name[5..], revolution);
            }
            else if (name == "step-extrusion-swapped-ascii")
            {
                var extrusion = (LegacyExtrusionSurface)step.Basis;
                await Assert.That(extrusion.SwapsSplineAxes).IsTrue();
                await Assert.That(step.Domain).IsEqualTo(extrusion.AnalyticDomain);
                await Close(step.Evaluate(1.25, -4).OffsetFrom(new(.25, 4.25, -3)));
            }
            else if (name == "step-bounded-extrusion-le")
            {
                await Assert.That(step.Basis).IsTypeOf<CurveBoundedSurface3d>();
                await Assert.That(step.Domain).IsEqualTo(new Bounds2d(-3, 2, 1, 5));
            }
            else if (name == "step-elliptic-extrusion-be")
            {
                var extrusion = (LegacyExtrusionSurface)step.Basis;
                await Assert.That(extrusion.Generator).IsTypeOf<LegacyConicCurve>();
                var conic = (LegacyConicCurve)extrusion.Generator;
                await Assert.That(conic.Kind).IsEqualTo(LegacyConicKind.Ellipse);
                await Assert.That(step.Domain).IsEqualTo(new Bounds2d(20, -2, 165, 3));
                await Close(step.Evaluate(90, 0).OffsetFrom(new(1, 3.25, 3)));
            }
            else
            {
                await Assert.That(step.Domain).IsEqualTo(new Bounds2d(2.5, -2.5, 4.5, .5));
                await Close(step.Evaluate(2, -3).OffsetFrom(new(1, 7, 1.75)));
            }
        }
    }

    private static async Task CheckRevolutionDefinition(string name, LegacyRevolutionSurface surface)
    {
        var (kind, insideOut, swapped, radius, parameter, expected) = name switch
        {
            "cylinder-inside-out-le" => (LegacyRevolutionKind.Cylinder, true, true, (double?)2.5, 2.0, new Point3d(3, -2, 5.5)),
            "cone-axial-be" => (LegacyRevolutionKind.Cone, false, false, (double?)1.5, 2.0, new Point3d(3, -2, 5.25)),
            "cone-unbounded-be" => (LegacyRevolutionKind.Cone, true, true, (double?)2, 2.0, new Point3d(3, -2, 5 - 2 * Math.Tan(Math.PI / 18))),
            "sphere-inside-out-be" => (LegacyRevolutionKind.Sphere, true, false, (double?)2.75, 0.0, new Point3d(1, -2, 5.75)),
            "sphere-poles-le" => (LegacyRevolutionKind.Sphere, false, true, (double?)2.75, 90.0, new Point3d(3.75, -2, 3)),
            "torus-swapped-le-v32" => (LegacyRevolutionKind.Torus, false, true, (double?)4.5, 90.0, new Point3d(2.25, -2, 7.5)),
            _ => (LegacyRevolutionKind.Revolution, false, true, (double?)null, 0.0, new Point3d(1, -2, 8.25)),
        };
        await Assert.That(surface.Kind).IsEqualTo(kind);
        await Assert.That(surface.IsInsideOut).IsEqualTo(insideOut);
        await Assert.That(surface.SwapsSplineAxes).IsEqualTo(swapped);
        await Assert.That(surface.ReferenceRadius).IsEqualTo(radius);
        await Assert.That(surface.Frame.Origin).IsEqualTo(new Point3d(1, -2, 3));
        await Assert.That(surface.HasPlanarGenerator).IsTrue();
        var hasSweep = name != "revolution-no-polar-be";
        await Assert.That(surface.SweepCurve is not null).IsEqualTo(hasSweep);
        await Assert.That(surface.SweepConversion.IsInitialized).IsEqualTo(hasSweep);
        await Assert.That(surface.SweepConversion.Knots.Length >= 2).IsEqualTo(hasSweep);
        await Close(surface.EvaluateStep(90, parameter).Position.OffsetFrom(expected));

        if (kind is LegacyRevolutionKind.Cylinder or LegacyRevolutionKind.Cone)
        {
            var line = (LegacyGeneratorLine)surface.Generator;
            await Assert.That(line.IsSplineReversed).IsEqualTo(insideOut);
            var generator = line.EvaluateStep(parameter).Position;
            var unrotated = surface.EvaluateStep(surface.StepDomain.Min.X, parameter).Position;
            var axis = surface.Frame.ZAxis;
            await Assert.That(generator.OffsetFrom(unrotated).Dot(axis)).IsEqualTo(0).Within(5e-11);
        }
        if (name == "cone-unbounded-be")
        {
            await Assert.That(surface.StepDomain.V.BoundaryKind).IsEqualTo(IntervalBoundaryKind.UnboundedMinimum);
            await Close(surface.EvaluateStep(110, surface.StepDomain.Max.Y).DerivativeU);
        }
        if (name == "sphere-poles-le")
        {
            await Close(surface.EvaluateStep(80, -90).DerivativeU);
            await Close(surface.EvaluateStep(80, 90).DerivativeU);
        }
    }

    private static async Task CheckRevolutionCharts(LegacyRevolutionSurface surface, double[] maps, double[] secondPartials)
    {
        for (var i = 0; i < maps.Length; i += 6)
        {
            var parameters = new Point2d(maps[i], maps[i + 1]);
            await Assert.That(surface.TryToStepParameters(parameters, out var step)).IsTrue();
            var expectedStep = new Point2d(maps[i + 2], maps[i + 3]);
            await Assert.That(step.DistanceTo(expectedStep)).IsEqualTo(0).Within(5e-9);
            await Assert.That(surface.TryToSplineParameters(expectedStep, out var restored)).IsTrue();
            await Assert.That(restored.DistanceTo(new Point2d(maps[i + 4], maps[i + 5]))).IsEqualTo(0).Within(5e-10);
        }
        for (var i = 0; i < secondPartials.Length; i += 11)
        {
            var jet = surface.EvaluateStep(secondPartials[i], secondPartials[i + 1]);
            await Close(jet.DerivativeUU.Subtract(ReadVector(secondPartials, i + 2)));
            await Close(jet.DerivativeUV.Subtract(ReadVector(secondPartials, i + 5)));
            await Close(jet.DerivativeVV.Subtract(ReadVector(secondPartials, i + 8)));
        }
    }

    private static async Task CompareSurfaceNativeWhenAvailable(ISurface3d surface, Bounds2d domain, byte[] bytes, ulong version,
        LegacyDatabaseEncoding encoding, bool jets, double[] parameters, double jetTolerance = 5e-11)
    {
        var actual = await LegacyNativeProbe.Evaluate("legacy-surface-probe", bytes, version, (int)encoding, jets, parameters);
        if (actual is null)
            return;
        var stride = jets ? 12 : 3;
        await Assert.That(actual.Length).IsEqualTo(5 + parameters.Length / 2 * stride);
        await Assert.That(actual[0]).IsEqualTo(bytes.Length);
        await Assert.That(ReadBounds(actual, 1)).IsEqualTo(domain);
        for (int i = 0, offset = 5; i < parameters.Length; i += 2, offset += stride)
            await CheckSample(surface, parameters[i], parameters[i + 1], actual, offset, jets, jetTolerance);
    }

    private static async Task CompareSurfaceChartsNativeWhenAvailable(byte[] bytes, ulong version, LegacyDatabaseEncoding encoding,
        Bounds2d domain, double[] stepParameters, double[] splineParameters)
    {
        var charts = await LegacyNativeProbe.Evaluate("legacy-surface-charts-probe", bytes, version, (int)encoding,
            jets: false, stepParameters);
        if (charts is null)
            return;
        await Assert.That(charts.Length).IsEqualTo(5 + stepParameters.Length * 2);
        await Assert.That(charts[0]).IsEqualTo(bytes.Length);
        await Assert.That(ReadBounds(charts, 1)).IsEqualTo(domain);
        for (int i = 0, offset = 5; i < stepParameters.Length; i += 2, offset += 4)
        {
            var nativeSpline = new Point2d(charts[offset], charts[offset + 1]);
            var nativeStep = new Point2d(charts[offset + 2], charts[offset + 3]);
            var sourceSpline = new Point2d(splineParameters[i], splineParameters[i + 1]);
            var sourceStep = new Point2d(stepParameters[i], stepParameters[i + 1]);
            await Assert.That(nativeSpline.DistanceTo(sourceSpline)).IsEqualTo(0).Within(5e-9);
            await Assert.That(nativeStep.DistanceTo(sourceStep)).IsEqualTo(0).Within(5e-9);
        }
    }

    private static async Task CheckSample(ISurface3d surface, double u, double v, double[] expected, int index, bool jets,
        double jetTolerance = 5e-11)
    {
        var point = ReadVector(expected, index).AsPoint();
        await Close(surface.Evaluate(u, v).OffsetFrom(point));
        if (jets)
        {
            var sample = surface.EvaluateWithDerivatives(u, v);
            await Close(sample.Point.OffsetFrom(ReadVector(expected, index + 3).AsPoint()));
            await Close(sample.DerivativeU.Subtract(ReadVector(expected, index + 6)), jetTolerance);
            await Close(sample.DerivativeV.Subtract(ReadVector(expected, index + 9)), jetTolerance);
        }
    }

    private static async Task CheckSample(ICurve3d curve, double parameter, double[] expected, int index)
    {
        var point = ReadVector(expected, index).AsPoint();
        var sample = curve.EvaluateJet(parameter, SplineKnotSide.Right);
        await Close(curve.Evaluate(parameter).OffsetFrom(point));
        await Close(sample.Position.OffsetFrom(point));
        await Close(sample.FirstDerivative.Subtract(ReadVector(expected, index + 3)));
        await Close(sample.SecondDerivative.Subtract(ReadVector(expected, index + 6)));
    }

    private static Vector3d ReadVector(double[] values, int index) =>
        new(values[index], values[index + 1], values[index + 2]);

    private static Bounds2d ReadBounds(double[] values, int index) =>
        new(values[index], values[index + 1], values[index + 2], values[index + 3]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("legacy_surface", "TEDTOOLKIT_LEGACY_SURFACE_REFERENCE");

    private static byte[] Bytes(IReadOnlyDictionary<string, double[]> reference, string name) =>
        Array.ConvertAll(reference[$"data-{name}"], value => checked((byte)value));

    private static async Task Close(Vector3d difference, double tolerance = 5e-11) =>
        await Assert.That(difference.Length).IsEqualTo(0.0).Within(tolerance);
}
