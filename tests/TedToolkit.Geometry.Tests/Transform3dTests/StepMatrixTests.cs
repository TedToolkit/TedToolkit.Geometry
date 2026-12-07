namespace TedToolkit.Geometry.Tests.Transform3dTests;

internal sealed class StepMatrixTests
{
    private static readonly Point3d Origin = new(1, 2, 3);

    [Test]
    public async Task Should_create_step_placements_like_solidcore()
    {
        var reference = await ReadReference();
        await Assert.That(Transform3d.TryCreateStepPlacement(Origin, out var basis)).IsTrue();
        await CheckMatrix(basis, reference["default-placement"]);
        await Assert.That(Transform3d.TryCreateStepPlacement(Origin, out var tilted, new(1, 2, 3), new(2, -4, 1))).IsTrue();
        await CheckMatrix(tilted, reference["tilted-placement"]);
        await Assert.That(Transform3d.TryCreateStepPlacement(Origin, out var fallback, new(3, 0, 1))).IsTrue();
        await CheckMatrix(fallback, reference["fallback-placement"]);
    }

    [Test]
    public async Task Should_compose_and_invert_signed_nonuniform_step_operators_like_solidcore()
    {
        var reference = await ReadReference();
        await Assert.That(Transform3d.TryCreateStepOperator(default, out var scaled, scale: 2, scaleY: 3)).IsTrue();
        await CheckMatrix(scaled, reference["nonuniform"]);
        await Assert.That(Transform3d.TryCreateStepOperator(Origin, out var shear, new(2, 1, 0), new(0, 3, 0),
            scale: 2, scaleZ: -4)).IsTrue();
        await CheckMatrix(shear, reference["shear"]);
        await Assert.That(shear.TryInvertAffine(out var inverse)).IsTrue();
        await CheckMatrix(inverse, reference["shear-inverse"]);
        var point = new Point3d(-.4, .3, 1.1);
        await Assert.That(inverse.Transform(shear.Transform(point)).OffsetFrom(point).Length).IsLessThan(1e-14);
        await Assert.That(Transform3d.TryCreateStepPlacement(Origin, out var placement, new(1, 2, 3), new(2, -4, 1))).IsTrue();
        await CheckMatrix(placement.Then(shear), reference["product"]);
    }

    [Test]
    public async Task Should_use_the_affine_inverse_acceptance_rules()
    {
        var reference = await ReadReference();
        await Assert.That(Transform3d.Identity.TryInvertAffine(out var identity)).IsTrue();
        await CheckMatrix(identity, reference["identity-inverse"]);
        var translation = Transform3d.Identity.Translate(new(2, -3, .5));
        await Assert.That(translation.TryInvertAffine(out var inverse)).IsTrue();
        await CheckMatrix(translation.Then(inverse), reference["translation-product"]);
        await Assert.That(Transform3d.TryCreateStepOperator(Origin, out var small, scale: 1e-6)).IsTrue();
        await Assert.That(small.TryInvertAffine(out var smallInverse)).IsTrue();
        await CheckMatrix(smallInverse, reference["small-inverse"]);
        var refusals = reference["refusals"];
        await Assert.That(Transform3d.TryCreateStepOperator(Origin, out var duplicate, yAxis: new(1, 0, 0))).IsTrue();
        await Assert.That(!duplicate.TryInvertAffine(out _)).IsEqualTo(refusals[0] == 1);
        await Assert.That(!Transform3d.TryCreateStepPlacement(Origin, out _, new(1, 0, 0), new(2, 0, 0))).IsEqualTo(refusals[1] == 1);
        await Assert.That(!Transform3d.TryCreateStepOperator(Origin, out _, scale: 0)).IsEqualTo(refusals[2] == 1);
        await Assert.That(!Transform3d.TryCreateStepOperator(Origin, out _, zAxis: default(Vector3d))).IsEqualTo(refusals[3] == 1);
        await Assert.That(Transform3d.TryCreateStepPlacement(new(double.PositiveInfinity, 0, 0), out _)).IsFalse();
        var matrix = new double[16];
        Transform3d.Identity.CopyRowVectorMatrixTo(matrix);
        matrix[3] = .1;
        await Assert.That(Transform3d.FromRowVectorMatrix(matrix).TryInvertAffine(out _)).IsFalse();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("step_matrix", "TEDTOOLKIT_STEP_MATRIX_REFERENCE");

    private static async Task CheckMatrix(Transform3d transform, double[] expected)
    {
        var actual = new double[16];
        transform.CopyRowVectorMatrixTo(actual);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(2e-14 * Math.Max(1, Math.Abs(expected[i])));
    }
}
