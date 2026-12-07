namespace TedToolkit.Geometry.Tests;

internal sealed class AffineVolumeTests
{
    /// <summary>Compares a translated shear and scale with the pinned transform volume.</summary>
    [Test]
    public async Task Should_evaluate_affine_axes_and_inverse_guesses()
    {
        var affine = (AffineVolume)ExactVolumeSplineFixture.Map("affine").Volume;
        var parameters = new Point3d(1.5, -2, .6);
        var jet = affine.EvaluateWithDerivatives(parameters);
        var row = (await CurvatureSampleReference.Read())["affine-volume-jet"];
        await VolumeCompositionFixture.Compare(jet.Point, row);
        await VolumeCompositionFixture.Compare(jet.DerivativeU.AsPoint(), row, 3);
        await VolumeCompositionFixture.Compare(jet.DerivativeV.AsPoint(), row, 6);
        await VolumeCompositionFixture.Compare(jet.DerivativeW.AsPoint(), row, 9);
        await VolumeCompositionFixture.Compare(affine.GetInverseParameterGuesses(jet.Point).Single(), row, 12);

        var partials = new Vector3d[9];
        affine.EvaluateDerivatives(parameters, 2, partials);
        await Assert.That(partials[1] == default && partials[3] == default && partials[4] == default &&
            partials[6] == default && partials[7] == default && partials[8] == default).IsTrue();
        var box = new Bounds3d(-1, -2, -.1, 1, 2, 1);
        var image = affine.GetImageBounds(box);
        await Assert.That(box.GetCorners().Select(affine.Evaluate).All(point =>
            image.AxisAligned.Contains(point, 2e-12) && image.Oriented.Contains(point, 2e-12))).IsTrue();
    }

    /// <summary>Checks that a rank-deficient map still evaluates but cannot return a unique inverse seed.</summary>
    [Test]
    public async Task Should_leave_singular_inverse_guesses_empty()
    {
        var volume = new AffineVolume(new(default, new(1, 0, 0), new(0, 1, 0), new Vector3d()));
        var point = volume.Evaluate(new(2, 3, 4));
        await Assert.That(point).IsEqualTo(new Point3d(2, 3, 0));
        await Assert.That(volume.GetInverseParameterGuesses(point).Length).IsEqualTo(0);
    }
}
