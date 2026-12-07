namespace TedToolkit.Geometry.Tests;

internal sealed class PeriodicExtentTests
{
    [Test]
    [Arguments("empty-fill", .2, .3, true)]
    [Arguments("empty-wrap", .8, .2, true)]
    [Arguments("empty-backward", .5, .2, false)]
    [Arguments("empty-full", 0d, 1d, true)]
    [Arguments("extend", .3, .6, true)]
    [Arguments("extend-wrap", .9, .3, true)]
    [Arguments("disjoint", .6, .7, true)]
    [Arguments("disjoint-wrap", .3, .5, true)]
    [Arguments("outside", 1.5, .3, true)]
    public async Task Should_match_native_directed_inclusion(string name, double from, double to, bool forward)
    {
        var native = await Native();
        var extent = name.StartsWith("empty-", StringComparison.Ordinal) ? PeriodicParameterInterval.Empty(1) :
            name == "disjoint-wrap" ? new(.8, .1, 1) : new(.2, .4, 1);
        var accepted = extent.TryIncludeInterval(from, to, forward, out var result);
        await AssertRow(native[name], result, accepted);
        if (name == "empty-fill")
        {
            await Assert.That(result.TryIncludeInterval(.3, .6, true, out var extension)).IsTrue();
            await AssertRow(native["extend"], extension, true);
        }
    }

    [Test]
    [Arguments("complement-empty")]
    [Arguments("complement-full")]
    [Arguments("complement-point")]
    [Arguments("complement-regular")]
    public async Task Should_match_native_complements(string name)
    {
        var native = await Native();
        var extent = name switch
        {
            "complement-empty" => PeriodicParameterInterval.Empty(1),
            "complement-full" => PeriodicParameterInterval.Full(1),
            "complement-point" => new(.3, .3, 1),
            _ => new(.2, .4, 1),
        };
        await AssertRow(native[name], extent.Complement(), true);
    }

    [Test]
    public async Task Should_match_native_bound_updates_and_preserve_the_receiver_on_failure()
    {
        var native = await Native();
        var extent = new PeriodicParameterInterval(.2, .4, 1);
        var set = extent.TryWithBounds(.5, .5, out var point, equalBoundsArePoint: true);
        await AssertRow(native["set-point"], point, set);
        set = point.TryWithBounds(.5, .5, out var full, period: 2);
        await AssertRow(native["set-full"], full, set);
        set = full.TryWithBounds(-.5, .5, out var unchanged);
        await Assert.That(set).IsEqualTo(native["set-invalid"][0] == 1d);
        await Assert.That(unchanged).IsEqualTo(full);
    }

    [Test]
    [Arguments("ordinary")]
    [Arguments("wrapped")]
    [Arguments("wrapped-low")]
    [Arguments("point")]
    [Arguments("empty")]
    public async Task Should_match_native_midpoint_membership_and_one_period_normalization(string name)
    {
        var native = await Native();
        var row = native[name];
        var extent = name switch
        {
            "wrapped" => new PeriodicParameterInterval(.8, .1, 1),
            "wrapped-low" => new(.9, .2, 1),
            "point" => new(.2, .2, 1),
            "empty" => PeriodicParameterInterval.Empty(1),
            _ => new(.2, .4, 1),
        };
        await Assert.That(extent.Midpoint).IsEqualTo(row[0]).Within(1e-15);
        await Assert.That(extent.Contains(.2)).IsEqualTo(row[1] == 1d);
        await Assert.That(extent.Contains(.95)).IsEqualTo(row[2] == 1d);
        await Assert.That(extent.Contains(.05)).IsEqualTo(row[3] == 1d);
        await Assert.That(extent.IsContainedBy(new(.8, .1, 1))).IsEqualTo(row[4] == 1d);
        await Assert.That(extent.IsDisjointFrom(new(.2, .4, 1))).IsEqualTo(row[5] == 1d);

        double[] samples = [-.25, 1.25, 1e-13, 1 - 1e-13, 2.25];
        for (var index = 0; index < samples.Length; index++)
            await Assert.That(extent.NormalizeValue(samples[index])).IsEqualTo(row[index + 6]);
    }

    private static async Task AssertRow(double[] row, PeriodicParameterInterval extent, bool accepted)
    {
        await Assert.That(accepted).IsEqualTo(row[0] == 1d);
        await Assert.That(extent.Start).IsEqualTo(row[1]);
        await Assert.That(extent.End).IsEqualTo(row[2]);
        await Assert.That(extent.Period).IsEqualTo(row[3]);
        await Assert.That(extent.IsFullPeriod).IsEqualTo(row[4] == 1d);
        await Assert.That(extent.IsEmpty).IsEqualTo(row[5] == 1d);
        await Assert.That(extent.CrossesSeam).IsEqualTo(row[6] == 1d);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("periodic_extent", "TEDTOOLKIT_PERIODIC_EXTENT_REFERENCE");
}
