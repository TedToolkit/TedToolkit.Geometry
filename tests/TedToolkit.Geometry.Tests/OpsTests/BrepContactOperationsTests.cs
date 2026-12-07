using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class BrepContactOperationsTests
{
    [Test]
    public async Task Should_match_the_pinned_batch_and_single_queries_on_the_same_records()
    {
        var native = await ReadNative();
        var first = Box(default);
        var touching = Box(new(1, 0, 0));
        var away = Box(new(5, 0, 0));
        var nested = Box(new(.25, .25, .25), .5);

        var batch = BrepOperations.MeetsEach(first, [(away, .1), (touching, 1e-9), (away, 5), (first, 1e-9), (nested, 1e-9)]);
        bool[] expected = [false, true, true, true, true];
        await Assert.That(batch.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < batch.Length; i++)
        {
            await Assert.That(batch[i]).IsEqualTo(expected[i]);
            await Assert.That(batch[i]).IsEqualTo(native["ops-batch"][i] == 1);
        }
        await Assert.That(BrepOperations.Meets(first, first, 1e-9)).IsEqualTo(native["ops-single"][0] == 1);
        await Assert.That(BrepOperations.Meets(first, away, .1)).IsEqualTo(native["ops-single"][1] == 1);
        await Assert.That(BrepOperations.MeetsEach(first, []).Length).IsEqualTo(0);
    }

    [Test]
    [Arguments("ops-gap", false, false, 4d)]
    [Arguments("ops-gap-reversed", true, false, 4d)]
    [Arguments("ops-gap-contained", false, true, .25)]
    public async Task Should_report_a_bracket_and_witness_in_operand_order(string key, bool reversed, bool contained, double exact)
    {
        var first = Box(default);
        var second = contained ? Box(new(.25, .25, .25), .5) : Box(new(5, 0, 0));
        if (reversed)
            (first, second) = (second, first);
        var gap = BrepOperations.GetBoundaryDistance(first, second);
        var row = (await ReadNative())[key];

        await Assert.That(row[0]).IsLessThanOrEqualTo(exact);
        await Assert.That(row[1]).IsGreaterThanOrEqualTo(exact);
        await Assert.That(gap.LowerBound).IsLessThanOrEqualTo(exact);
        await Assert.That(gap.UpperBound).IsGreaterThanOrEqualTo(exact);
        await Assert.That(gap.UpperBound - gap.LowerBound).IsLessThan(1e-6 * Math.Max(1, gap.UpperBound));
        var p = ToPoint(gap.Witness.First);
        var q = ToPoint(gap.Witness.Second);
        await Assert.That(q.OffsetFrom(p).Length).IsEqualTo(exact).Within(1e-6);
        if (contained)
        {
            await Assert.That(IsOnCube(p, 0, 1)).IsTrue();
            await Assert.That(IsOnCube(q, .25, .75)).IsTrue();
        }
        else
        {
            await Assert.That(p.X).IsEqualTo(reversed ? 5 : 1).Within(1e-10);
            await Assert.That(q.X).IsEqualTo(reversed ? 1 : 5).Within(1e-10);
        }
    }

    [Test]
    public async Task Should_report_the_unresolved_operand_and_its_bracket()
    {
        var native = await ReadNative();
        var first = Box(default);
        var touching = Box(new(1, 0, 0));
        var away = Box(new(5, 0, 0));
        await CheckUnresolved(() => BrepOperations.MeetsEach(first, [(touching, 1e-9), (away, 4), (first, 1e-9)]),
            native["ops-batch-undecided"]);
        await CheckUnresolved(() => BrepOperations.GetBoundaryDistance(first, away, 1e-30), native["ops-distance-undecided"]);
        await Assert.That(native["ops-invalid"][0]).IsEqualTo(1);
        await Assert.That(() => BrepOperations.Meets(first, away, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(native["ops-invalid"][1]).IsEqualTo(1);
        await Assert.That(() => BrepOperations.GetBoundaryDistance(first, away, double.PositiveInfinity))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static async Task CheckUnresolved(Action action, double[] native)
    {
        BrepContactUndeterminedException? failure = null;
        try
        {
            action();
        }
        catch (BrepContactUndeterminedException exception)
        {
            failure = exception;
        }
        await Assert.That(failure).IsNotNull();
        await Assert.That(failure!.OperandIndex).IsEqualTo((int)native[0]);
        await Assert.That(failure.LowerBound).IsLessThanOrEqualTo(4);
        await Assert.That(failure.UpperBound).IsGreaterThanOrEqualTo(4);
        await Assert.That(failure.UpperBound - failure.LowerBound).IsLessThan(1e-6);
    }

    private static bool IsOnCube(Point3d point, double min, double max) =>
        point.X >= min && point.X <= max && point.Y >= min && point.Y <= max && point.Z >= min && point.Z <= max &&
        (point.X == min || point.X == max || point.Y == min || point.Y == max || point.Z == min || point.Z == max);

    private static Point3d ToPoint(Coordinate3 point) => new(point.X, point.Y, point.Z);

    private static BrepRecord Box(Point3d origin, double size = 1) =>
        BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.FromEulerAngles(0, 0, 0, origin), size, size, size));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("body_contact", "TEDTOOLKIT_BODY_CONTACT_SOLIDCORE_REFERENCE");
}
