using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class GetOffsetExtensionReachTests
{
    private const string Reference = "TEDTOOLKIT_OFFSET_REACH_REFERENCE";

    /// <summary>Compares corner reach, stationary neighbors, seam skipping and absent neighbors on the native records.</summary>
    [Test]
    [Arguments("box")]
    [Arguments("shear")]
    [Arguments("cylinder")]
    [Arguments("sheet")]
    public async Task Should_match_native_reach_on_each_face_and_side(string name)
    {
        var (raw, samples) = await SolidCoreReference.ReadRecord("offset_reach", Reference, $"{name}-record");
        var record = BrepConverter.FromSolidCoreRecord(raw);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var expected = samples[name];
        var faces = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        await Assert.That(expected.Length).IsEqualTo(6 * faces.Length);
        foreach (var face in faces)
        {
            var row = 6 * face.Index;
            var side = new BrepFaceUse(face, expected[row] != 0);
            await Compare(body.GetOffsetExtensionReach(side, .25), expected[row + 1]);
            await Compare(body.GetOffsetExtensionReach(side, -.25), expected[row + 2]);
            await Compare(body.GetOffsetExtensionReach(side with { IsReversed = !side.IsReversed }, .25), expected[row + 3]);
            await Compare(body.GetOffsetExtensionReach(side, .25, faces), expected[row + 4]);
            await Compare(BrepOperations.GetOffsetExtensionReach(record, side, .25, faces.AsSpan(0, 1)), expected[row + 5]);
        }
    }

    /// <summary>Checks an exact right-angle corner, a valid zero result, and invalid or canceled requests.</summary>
    [Test]
    public async Task Should_distinguish_zero_reach_from_an_invalid_scan()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3);
        var side = new BrepFaceUse(new(0), false);
        await Compare(body.GetOffsetExtensionReach(side, .25), Math.Sqrt(2) * .25);
        await Compare(body.GetOffsetExtensionReach(side, 0), 0);
        await Assert.That(() => body.GetOffsetExtensionReach(side, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.GetOffsetExtensionReach(side, .25, [new(6)])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.GetOffsetExtensionReach(side, .25, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static async Task Compare(double? observed, double expected)
    {
        await Assert.That(observed.HasValue).IsEqualTo(expected >= 0);
        if (observed is { } length)
            await Assert.That(length).IsEqualTo(expected).Within(1e-9);
    }
}
