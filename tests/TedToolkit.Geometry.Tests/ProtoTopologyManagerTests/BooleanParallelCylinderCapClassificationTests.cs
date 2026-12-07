// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cap classification in solidcore-ops/tests/boolean.rs::two_cylinders_overlapping_a_hair_past_the_contact_tolerance_join_as_one_solid.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class BooleanParallelCylinderCapClassificationTests
{
    [Test]
    [Arguments(1.5e-5, 1e-5, false)]
    [Arguments(1.5e-5, 2e-5, true)]
    [Arguments(1.99e-5, 1e-5, true)]
    [Arguments(1.99e-5, 2e-5, false)]
    public async Task Should_classify_both_thin_cap_lenses_as_same_boundary_and_the_remainders_as_outside(
        double overlap, double tolerance, bool reverseOperands)
    {
        var first = Rod(26);
        var second = Rod(36 - overlap);
        if (reverseOperands)
            (first, second) = (second, first);
        var contacts = ProtoTopologyManager.IntersectBodyFaces(first, second, tolerance, applyBooleanStripRules: true);
        var result = Brep.ClassifyBooleanFaces(contacts, tolerance);

        await Assert.That(contacts.CoincidentFaces.Length).IsEqualTo(2);
        foreach (var cap in contacts.CoincidentFaces)
        {
            var firstCap = contacts.Topology.GetCoincidentFace(cap, first: true).Face;
            var secondCap = contacts.Topology.GetCoincidentFace(cap, first: false).Face;
            await CheckCap(result.First, firstCap);
            await CheckCap(result.Second, secondCap);
        }

        static async Task CheckCap(BooleanFragmentBody result, BrepFaceId cap)
        {
            var fragments = result.Imprint.FaceDescendants[cap];
            await Assert.That(fragments.Length).IsEqualTo(2);
            var lens = fragments.Single(fragment => result.Body.GetFaceEdgeIds(fragment).Length == 2);
            var remainder = fragments.Single(fragment => fragment != lens);
            await Assert.That(result.Locations[lens.Index]).IsEqualTo(BooleanFaceLocation.SameBoundary);
            await Assert.That(result.Locations[remainder.Index]).IsEqualTo(BooleanFaceLocation.Outside);
        }
    }

    private static Brep Rod(double x)
    {
        var (sin, cos) = Math.SinCos(.6131);
        if (!Frame3d.TryCreateOrthonormal(new(x, 0, -30), new(cos, sin, 0), new(-sin, cos, 0), out var frame))
            throw new InvalidOperationException("The source cylinder frame could not be represented.");
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(frame, 5, 60));
        return BrepConverter.ToKernel(record, validateTopology: true);
    }
}
