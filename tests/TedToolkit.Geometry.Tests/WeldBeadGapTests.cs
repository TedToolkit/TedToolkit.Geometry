// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the SolidCore weld_bead::joint refusal and BlendFailure::WeldNotBuilt.

namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadGapTests
{
    [Test]
    [Arguments(1, 4, true)]
    [Arguments(4, 1, true)]
    [Arguments(2, 2, false)]
    public async Task Straight_planar_joint_should_name_an_obtuse_toe_on_either_support(double first, double second, bool obtuse)
    {
        var joint = new LineSegment3d(new(0, 0, 0), new(0, 0, 8));
        var built = WeldBeadGeometry.TryCreateStraightSolids(joint, new(1, 0, 0), new(.5, Math.Sqrt(3) / 2, 0),
            ChamferSize.FromSetbacks(first, second), 0, [], out var solids, out var failure);
        await Assert.That(built).IsEqualTo(!obtuse);
        if (obtuse)
        {
            await Assert.That(solids).IsEmpty();
            await Assert.That(failure.GetUnsupportedGap()).IsEqualTo(WeldBeadGap.ObtuseToe);
            await Assert.That(failure.GetUnsupportedGap()!.Value.GetMessage()).IsEqualTo(
                "unsupported: a weld bead with an obtuse toe (one leg at most the other's cosine of the angle between the faces) is not built yet");
        }
        else
        {
            await Assert.That(solids.Length).IsEqualTo(1);
            await Assert.That(failure.GetUnsupportedGap()).IsNull();
        }
    }

    [Test]
    public async Task Should_distinguish_the_seven_native_unsupported_cases_and_unrelated_refusals()
    {
        string[] identifyingPhrases =
        [
            "meeting at a vertex", "a concave weld bead", "a convex weld bead on a joint",
            "a straight edge between two planes", "another face of the part stands over it", "an obtuse toe",
            "its strip from the root to the toe",
        ];
        var reasons = Enum.GetValues<WeldBeadGap>();
        await Assert.That(reasons.Length).IsEqualTo(identifyingPhrases.Length);
        for (var i = 0; i < reasons.Length; ++i)
        {
            var message = reasons[i].GetMessage();
            await Assert.That(message.StartsWith("unsupported: ", StringComparison.Ordinal)).IsTrue();
            await Assert.That(message.Contains(identifyingPhrases[i], StringComparison.Ordinal)).IsTrue();
        }
        foreach (var refusal in Enum.GetValues<StraightWeldBeadRefusal>().Where(r => r != StraightWeldBeadRefusal.ObtuseToe))
            await Assert.That(new StraightWeldBeadFailure(refusal).GetUnsupportedGap()).IsNull();
        await Assert.That(() => ((WeldBeadGap)(-1)).GetMessage()).Throws<ArgumentOutOfRangeException>();
    }
}
