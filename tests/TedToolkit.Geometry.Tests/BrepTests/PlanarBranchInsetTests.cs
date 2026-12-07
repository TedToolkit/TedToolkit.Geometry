// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class PlanarBranchInsetTests
{
    [Test]
    [Arguments("crossed")]
    [Arguments("meeting")]
    [Arguments("wide")]
    [Arguments("low-wide")]
    [Arguments("mixed")]
    [Arguments("two-wide")]
    [Arguments("rotated-crossed")]
    [Arguments("tilted-wide")]
    [Arguments("positive-sliver")]
    public async Task Should_match_the_native_inset_of_convex_planar_branches(string key)
    {
        var observations = await SolidCoreReference.ReadObservations("planar_branch_insets", "TEDTOOLKIT_PLANAR_BRANCH_INSETS_REFERENCE");
        var expected = observations[key];
        var source = ReadStock(key);
        var originalFaces = source.Faces.Length;
        var originalVolume = source.GetVolume(1e-8);
        var record = BrepConverter.ToRecordWithRadialUses(source);

        if (expected[0] < 0)
        {
            await Assert.That(() => BrepOperations.OffsetSolid(record, -2)).Throws<InvalidOperationException>();
        }
        else
        {
            var portable = BrepOperations.OffsetSolid(record, -2);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            var result = BrepConverter.ToKernel(portable, validateTopology: true);
            await Assert.That(result.IsManifoldSolid).IsTrue();
            await Assert.That(result.CheckSoundness().IsSoundResult(inputWasManifoldSolid: true)).IsEqualTo(expected[0] == 1);
            await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length, result.Regions.Length))
                .IsEqualTo(((int)expected[1], (int)expected[2], (int)expected[3], (int)expected[4]));
            await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(expected[5]).Within(1e-6);
            await Assert.That(result.GetVolume(1e-8)).IsEqualTo(expected[6]).Within(1e-6);
        }
        await Assert.That(source.Faces.Length).IsEqualTo(originalFaces);
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(originalVolume);
    }

    [Test]
    public async Task Should_keep_the_analytic_inset_when_the_native_edge_step_refuses_a_tilted_consumed_boss()
    {
        var observations = await SolidCoreReference.ReadObservations("planar_branch_insets", "TEDTOOLKIT_PLANAR_BRANCH_INSETS_REFERENCE");
        await Assert.That(observations["tilted-crossed"][0]).IsEqualTo(-1);

        var source = ReadStock("tilted-crossed");
        var portable = BrepOperations.OffsetSolid(BrepConverter.ToRecordWithRadialUses(source), -2);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckSoundness().IsSoundResult(inputWasManifoldSolid: true)).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(36 * 26 * 16).Within(1e-6);
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(2 * (36 * 26 + 36 * 16 + 26 * 16)).Within(1e-6);
        var vertices = result.Vertices.ToArray();
        foreach (var x in new[] { 2d, 38d })
            foreach (var y in new[] { 2d, 28d })
                foreach (var z in new[] { 2d, 18d })
                {
                    var corner = TiltedPlacement.Transform(new Point3d(x, y, z));
                    await Assert.That(vertices.Any(vertex => vertex.Point.OffsetFrom(corner).Length < 1e-8)).IsTrue();
                }
    }

    [Test]
    public async Task Should_preserve_distinct_mass_attributes_on_the_displaced_roof_and_boss_cap()
    {
        var roof = new BrepFaceMassAttribute(2, .2);
        var cap = new BrepFaceMassAttribute(3, .4);
        var source = ReadStock("wide");
        for (var i = 0; i < source.Faces.Length; i++)
        {
            var face = source.GetFace(new(i));
            if (IsHorizontalAt(face, 20))
                source = source.WithFaceMassAttribute(new(i), roof);
            if (IsHorizontalAt(face, 25))
                source = source.WithFaceMassAttribute(new(i), cap);
        }

        var result = source.OffsetSolid(-2);
        var faces = result.Faces.ToArray();
        await Assert.That(faces.Single(face => IsHorizontalAt(face, 18)).MassAttribute).IsEqualTo(roof);
        await Assert.That(faces.Single(face => IsHorizontalAt(face, 23)).MassAttribute).IsEqualTo(cap);
    }

    [Test]
    public async Task Should_only_certify_a_nearly_opposing_pair_when_it_separates_the_whole_cell()
    {
        var cell = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 4, 4);
        const double tilt = 1d / 4194304;
        // Give the X-max support a slight tilt while retaining the box's simple incidence.
        PlanarCellSupport[] supports =
        [
            new(new(0, 0, -1), 0, false), new(new(0, 0, 1), 4, false),
            new(new(-1, 0, 0), 0, false), new(new(1, tilt, 0), 2, false),
            new(new(0, -1, 0), 0, false), new(new(0, 1, 0), 4, false),
        ];

        var consumed = cell.IsPlanarBranchConsumed(supports, 1, 0, default, out _);
        var leavesInterior = cell.IsPlanarBranchConsumed(supports, 1 - tilt / 2, 0, default, out _);

        await Assert.That(consumed).IsTrue();
        await Assert.That(leavesInterior).IsFalse();
    }

    private static bool IsHorizontalAt(BrepFace face, double z) => face.Surface.ControlPoints.ToArray()
        .All(point => Math.Abs(point.Z - z) < 1e-10);

    private static Transform3d TiltedPlacement => new(new(17, -8, 5), new(.6, .8, 0), new(-.48, .36, .8), new(.64, -.48, .6));

    private static Brep ReadStock(string key)
    {
        (double X, double Y, double Width, double Depth, double Height)[] branches = key switch
        {
            "crossed" or "rotated-crossed" or "tilted-crossed" => [(16, 10, 3, 10, 5)],
            "meeting" => [(16, 10, 4, 8, 5)],
            "wide" or "tilted-wide" => [(16, 10, 8, 8, 5)],
            "low-wide" => [(16, 10, 8, 8, .5)],
            "mixed" => [(3, 10, 3, 10, 5), (16, 10, 8, 8, 5)],
            "two-wide" => [(6, 5, 8, 8, 5), (24, 12, 8, 8, 3)],
            "positive-sliver" => [(16, 10, 4.000002, 8, 5)],
            _ => throw new ArgumentException("Unknown native branch inset.", nameof(key)),
        };
        var stock = BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 20);
        foreach (var (x, y, width, depth, height) in branches)
        {
            var boss = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, y, 20)), width, depth, height);
            stock = Brep.Boolean(stock, boss, BrepBooleanOperation.Union);
        }
        return key switch
        {
            "rotated-crossed" => stock.Transform(new(new(17, -8, 5), new(.6, .8, 0), new(-.8, .6, 0), new(0, 0, 1))),
            "tilted-crossed" or "tilted-wide" => stock.Transform(TiltedPlacement),
            _ => stock,
        };
    }
}
