namespace TedToolkit.Geometry.Tests.ParameterIntervalTests;

internal sealed class ParameterBoxTests
{
    [Test]
    public async Task Should_match_native_parameter_vector_clamping()
    {
        var native = await SolidCoreReference.ReadObservations("parameter_box", "TEDTOOLKIT_PARAMETER_BOX_REFERENCE");
        var domain = new ParameterBox([new(0, 1), new(0, 2), ParameterInterval.Unbounded]);
        double[] destination = [9, -4, 15];
        ulong[] counts = [5, 3, 8];
        bool[] periodic = [false, true, false];
        await Check("mixed", domain.Clamp([2, 3, 7], destination, periodic, counts), counts);
        await Check("tolerance", domain.Clamp([-5e-13, 4, -7], destination, periodic, counts), counts);
        await Check("without-counts", domain.Clamp([-2, 5, 1], destination), []);
        await Assert.That(native["short-input"][0]).IsEqualTo(1);
        await Assert.That(() => domain.Clamp([1], destination)).Throws<ArgumentException>();

        var overlapping = new double[] { 2, 3, 7, 15 };
        await Assert.That(domain.Clamp(overlapping.AsSpan(0, 3), overlapping.AsSpan(1), periodic)).IsTrue();
        await Assert.That(overlapping.AsSpan(1).SequenceEqual([1, 1, 15])).IsTrue();

        async Task Check(string name, bool changed, ulong[] observedCounts)
        {
            var expected = native[name];
            await Assert.That(changed).IsEqualTo(expected[0] == 1);
            await Assert.That(destination.AsSpan().SequenceEqual(expected.AsSpan(1, domain.Dimension))).IsTrue();
            for (var i = 0; i < observedCounts.Length; i++)
                await Assert.That(observedCounts[i]).IsEqualTo((ulong)expected[1 + domain.Dimension + i]);
        }
    }
}
