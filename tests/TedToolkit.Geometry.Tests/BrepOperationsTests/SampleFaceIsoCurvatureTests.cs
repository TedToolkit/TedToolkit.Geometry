using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SampleFaceIsoCurvatureTests
{
    /// <summary>Checks both UV axes, recorded face ordering, and the omission of a singular station.</summary>
    [Test]
    [Arguments("cylinder", 0, SurfaceParameterAxis.U, .5, 0d, 1d, 5)]
    [Arguments("pole", 1, SurfaceParameterAxis.V, .5, 0d, 1d, 5)]
    [Arguments("crease", 2, SurfaceParameterAxis.U, .5, 0d, 1d, 5)]
    [Arguments("cylinder-reverse-v", 0, SurfaceParameterAxis.V, .25, .8, .2, 4)]
    public async Task Should_match_the_pinned_face_by_record_order(string name, int face, SurfaceParameterAxis axis,
        double fixedParameter, double start, double end, int count)
    {
        var result = BrepOperations.SampleFaceIsoCurvature(PortableCurvatureGeometry.Faces(), new(face), axis,
            fixedParameter, start, end, count);
        await CurvatureSampleReference.Check($"ops-iso-{name}", result);
    }

    /// <summary>Checks rejection of invalid face IDs, parameters and sampling counts from the portable query.</summary>
    [Test]
    public async Task Should_reject_invalid_portable_face_queries()
    {
        var body = PortableCurvatureGeometry.Faces();
        var expected = (await CurvatureSampleReference.Read())["ops-iso-invalid"];
        Action[] rejected =
        [
            () => BrepOperations.SampleFaceIsoCurvature(body, new(3), SurfaceParameterAxis.U, .5, 0, 1, 5),
            () => BrepOperations.SampleFaceIsoCurvature(body, new(0), SurfaceParameterAxis.U, double.PositiveInfinity, 0, 1, 5),
            () => BrepOperations.SampleFaceIsoCurvature(body, new(0), SurfaceParameterAxis.U, .5, 0, double.NaN, 5),
            () => BrepOperations.SampleFaceIsoCurvature(body, new(0), SurfaceParameterAxis.U, .5, 0, 1, 1),
            () => BrepOperations.SampleFaceIsoCurvature(body, new(0), SurfaceParameterAxis.U, .5, 0, 1, 2001),
        ];
        await Assert.That(expected.Length).IsEqualTo(rejected.Length);
        await Assert.That(expected.All(flag => flag == 1)).IsTrue();
        foreach (var query in rejected)
            await Assert.That(query).Throws<ArgumentOutOfRangeException>();
    }
}
