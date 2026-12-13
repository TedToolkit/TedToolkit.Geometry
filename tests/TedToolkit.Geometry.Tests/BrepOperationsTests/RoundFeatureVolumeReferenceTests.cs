// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays transposed_pins_lie_within_their_sums_rounding_of_the_references and
// cone_pit_volume_at_the_default_accuracy_is_converged in fork_eb883ad_keep_features.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RoundFeatureVolumeReferenceTests
{
    [Test]
    [Arguments("cylinder", 9, 23528.16549340516)]
    [Arguments("cone", 11, 23501.985554625244)]
    [Arguments("pocket", 9, 23427.540827906978)]
    public async Task Default_volume_stays_within_the_native_rounding_bound(string kind, int faceCount, double reference)
    {
        var blank = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        var pocket = kind == "pocket";
        var frame = Frame3d.Identity.Translate(new(20, 4, pocket ? 15 : 20));
        var feature = kind switch
        {
            "cylinder" => BrepPrimitives.CreateCylinder(frame, 2, 5),
            "cone" => BrepPrimitives.CreateCone(frame, 2, 1, 5),
            "pocket" => BrepPrimitives.CreateCone(frame, 1, 2, 5.5),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
        var stock = Brep.Boolean(blank, feature, pocket ? BrepBooleanOperation.Difference : BrepBooleanOperation.Union);
        var edge = stock.ClosestEdgeTo(new(20, 0, 20))!.Value.Edge!.Value;
        var ok = BrepOperations.TryRoundSelectedEdgesWithRefusal(BrepConverter.ToRecordWithRadialUses(stock),
            [new(edge, 8)], out var record, out _, out var refusal);
        await Assert.That(ok).IsTrue();
        await Assert.That(refusal).IsNull();
        var body = BrepConverter.ToKernel(record!, validateTopology: true);
        await Assert.That(body.Faces.Length).IsEqualTo(faceCount);
        var usual = body.GetVolume(1e-7);
        // The input reference is the nearest double to the independently integrated 70-digit volume.
        var halfUlp = (Math.BitIncrement(reference) - reference) / 2;
        var nu = Math.ScaleB(faceCount - 1d, -53);
        var gamma = nu / (1 - nu);
        await Assert.That(2 * (Math.Abs(usual - reference) + halfUlp))
            .IsLessThanOrEqualTo(gamma * Math.Abs(usual));
        if (pocket)
        {
            var tight = body.GetVolume(1e-12);
            await Assert.That(Math.Abs(usual - tight)).IsLessThanOrEqualTo(gamma * Math.Abs(tight));
        }
    }
}
