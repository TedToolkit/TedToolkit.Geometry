namespace TedToolkit.Geometry.Tests;

internal sealed class VolumeCompositionTests
{
    /// <summary>Checks the chain rule through three maps whose frames differ, including mixed partials.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_compose_volume_jets(bool inModel)
    {
        var map = VolumeCompositionFixture.Create();
        var parameter = new Point3d(2, 1, 1.2);
        var values = new Vector3d[19];
        var result = inModel
            ? map.MapDerivatives(map.Frame.ToWorld(parameter), 3, values)
            : map.EvaluateDerivatives(parameter, 3, values);
        var reference = await CurvatureSampleReference.Read();
        var native = reference[inModel ? "volume-chain-model" : "volume-chain-parameters"];
        await VolumeCompositionFixture.Compare(result, native);
        for (var i = 0; i < values.Length; i++)
            await VolumeCompositionFixture.Compare(values[i].AsPoint(), native, 3 * (i + 1));
        await Assert.That(result.OffsetFrom(map.Evaluate(parameter)).Length).IsLessThan(2e-13);

        var inverse = map.GetInverseParameterGuesses(result);
        await Assert.That(inverse.Length * 3).IsEqualTo(reference["volume-chain-inverse"].Length);
        for (var i = 0; i < inverse.Length; i++)
            await VolumeCompositionFixture.Compare(inverse[i], reference["volume-chain-inverse"], 3 * i);
        await Assert.That(inverse[0].OffsetFrom(parameter).Length).IsLessThan(2e-13);
    }

    /// <summary>Preserves the two inverse candidates at the last map's angular seam.</summary>
    [Test]
    public async Task Should_propagate_both_inverse_seam_branches()
    {
        var frame = Frame3d.Identity;
        var firstMap = new TwistVolume(frame, 10);
        var chain = firstMap.Then(new BendVolume(frame, 2.7, 1e-4));
        var parameter = new Point3d(2.5, 2.7 * Math.PI, 0);
        var result = chain.Evaluate(parameter);
        var guesses = chain.GetInverseParameterGuesses(result).OrderBy(point => point.Y).ToArray();
        var native = (await CurvatureSampleReference.Read())["volume-chain-seam"];
        await Assert.That(guesses.Length).IsEqualTo(2);
        await Assert.That(native.Length).IsEqualTo(6);
        for (var i = 0; i < guesses.Length; i++)
        {
            await VolumeCompositionFixture.Compare(guesses[i], native, 3 * i);
            await Assert.That(chain.Evaluate(guesses[i]).OffsetFrom(result).Length).IsLessThan(2e-13);
        }
        await Assert.That(firstMap.Evaluate(parameter)).IsEqualTo(parameter);
    }
}
