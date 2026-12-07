using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CurvedMeasureClosureTests
{
    /// <summary>Compares the volume and moments of the shared edges, trim lifts and their closing strips.</summary>
    [Test]
    [Arguments("cylinder")]
    [Arguments("rim-gap")]
    [Arguments("affine-corner-gap")]
    [Arguments("non-affine")]
    [Arguments("non-affine-corner-gap")]
    [Arguments("non-affine-outside")]
    [Arguments("rational-outside")]
    [Arguments("rational-positive-denominator")]
    public async Task Should_match_pinned_volume_and_mass_properties_for_tolerant_boundaries(string scenario)
    {
        var (record, observations) = await SolidCoreReference.ReadRecord("curved_measure_closure",
            "TEDTOOLKIT_CURVED_MEASURE_CLOSURE_REFERENCE", $"{scenario}-record");
        var expected = observations[scenario];
        var portable = SolidCoreBrepReference.Read(record);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(expected[0]).Within(2e-7);
        await Assert.That(body.TryGetMassProperties(1.25, new(.25, -.5, .75), out var result, 1e-9)).IsTrue();
        double[] measured = [result.Volume, result.SurfaceArea, result.Mass, result.Centroid.X, result.Centroid.Y,
            result.Centroid.Z, result.MomentsOfInertia.X, result.MomentsOfInertia.Y, result.MomentsOfInertia.Z,
            result.ProductsOfInertia.X, result.ProductsOfInertia.Y, result.ProductsOfInertia.Z];
        for (var i = 0; i < measured.Length; i++)
            await Assert.That(measured[i]).IsEqualTo(expected[i + 1]).Within(3e-7).Because($"measure component {i + 1}");

        if (scenario == "rim-gap")
        {
            const double radius = 2;
            const double height = 3;
            await Assert.That(result.Volume).IsEqualTo(Math.PI * radius * radius * height).Within(2e-7);
            await Assert.That(result.SurfaceArea).IsLessThan(2 * Math.PI * radius * (radius + height) - .02);
        }
        if (scenario == "non-affine-corner-gap")
            await Assert.That(result.Volume).IsEqualTo(24.003).Within(2e-7);
        if (scenario == "rational-positive-denominator")
        {
            var support = body.Faces[1].NurbsForm;
            await Assert.That(CertifiedSplinePartials.TryCertifyContinuedWeights(support, new(0, 0, 2.04, 3))).IsTrue();
            await Assert.That(result.Volume).IsEqualTo(24.00304).Within(2e-7);
        }
    }

    /// <summary>Distinguishes a positive denominator from one that reaches or crosses zero outside the knot domain.</summary>
    [Test]
    [Arguments(.000025, true)]
    [Arguments(0, false)]
    [Arguments(-.000001, false)]
    public async Task Should_certify_the_exterior_denominator_after_subdivision(double minimum, bool accepted)
    {
        const double center = 1.01;
        var first = center * center + minimum;
        var middle = center * (center - 1) + minimum;
        var last = (center - 1) * (center - 1) + minimum;
        var surface = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 1, 0), new(1, 0, 1), new(1, 1, 1), new(2, 0, 0), new(2, 1, 0)],
            [0, 0, 0, 2, 2, 2], [0, 0, 1, 1], [first, first, middle, middle, last, last]);

        await Assert.That(() => surface.ExtendToParameter(2.04, SurfaceParameterAxis.U)).Throws<ArithmeticException>();
        await Assert.That(CertifiedSplinePartials.TryCertifyContinuedWeights(surface, new(0, 0, 2.04, 1)))
            .IsEqualTo(accepted);
    }
}
