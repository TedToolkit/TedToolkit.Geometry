namespace TedToolkit.Geometry.Tests;

internal sealed class VolumeKnotContinuitiesTests
{
    /// <summary>Compares multiplicities and representational continuity in each axis, including a full knot break.</summary>
    [Test]
    [Arguments("u", VolumeParameterAxis.U)]
    [Arguments("v", VolumeParameterAxis.V)]
    [Arguments("w", VolumeParameterAxis.W)]
    public async Task Should_classify_the_interior_knot_planes(string name, VolumeParameterAxis axis)
    {
        var volume = BSplineVolumeFixture.Create();
        var references = await CurvatureSampleReference.Read();
        var native = references[$"spline-volume-knots-{name}"];
        var (minimum, knots) = volume.GetKnotContinuities(axis);
        await Assert.That(volume.GetDegree(axis)).IsEqualTo((int)native[0]);
        await Assert.That(ToNativeOrder(minimum, interiorMinimum: true)).IsEqualTo((int)native[1]);
        await Assert.That(knots.Length).IsEqualTo((native.Length - 2) / 3);
        for (var i = 0; i < knots.Length; i++)
        {
            var at = 2 + 3 * i;
            await Assert.That(knots[i].Parameter).IsEqualTo(native[at]);
            await Assert.That(knots[i].Multiplicity).IsEqualTo((int)native[at + 1]);
            await Assert.That(ToNativeOrder(knots[i].GuaranteedOrder, interiorMinimum: false)).IsEqualTo((int)native[at + 2]);
        }
        await Assert.That(volume.HasKnotDiscontinuities).IsEqualTo(references["spline-volume-status"][0] == 1);
    }

    private static int ToNativeOrder(int? order, bool interiorMinimum) => order switch
    {
        null => interiorMinimum ? 13 : 1,
        < 0 => 1,
        0 => 2,
        1 => 7,
        2 => 10,
        3 => 12,
        _ => 13,
    };
}
