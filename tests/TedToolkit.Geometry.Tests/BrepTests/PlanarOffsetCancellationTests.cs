// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class PlanarOffsetCancellationTests
{
    private const double Tolerance = 1e-7;

    [Test]
    [Arguments("partial")]
    [Arguments("identical")]
    [Arguments("hole")]
    [Arguments("split")]
    [Arguments("disjoint")]
    [Arguments("touching")]
    [Arguments("concentric-disks")]
    [Arguments("crossing-disks")]
    [Arguments("ordered-pairs")]
    public async Task Should_match_the_pinned_planar_remainders_by_source_after_record_conversion(string key)
    {
        var reference = await SolidCoreReference.ReadObservations("planar_offset_cancellation", "TEDTOOLKIT_PLANAR_OFFSET_CANCELLATION_REFERENCE");
        var expected = reference[key];
        var source = ReadCase(key);
        var patches = new PlanarOffsetPatch[source.Length];
        for (var i = 0; i < source.Length; i++)
        {
            source[i] = source[i].WithFaceMassAttribute(new(0), new(i + 1, .1 * i));
            patches[i] = new(new(new(i), i != 0), new(100 + i));
        }
        var original = BrepStitcher.Compose(source);
        var record = BrepConverter.ToRecordWithRadialUses(original);

        var cancelled = BrepOperations.CancelOppositePlanarPatches(record, patches, Tolerance);
        cancelled.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(cancelled.Body, validateTopology: true);
        await Assert.That(cancelled.SourceFaces.Length).IsEqualTo(restored.Faces.Length);
        await Assert.That(restored.CheckTopology()).IsEmpty();
        await Assert.That(original.Faces.Length).IsEqualTo(source.Length);

        for (var i = 0; i < source.Length; i++)
        {
            var faces = Enumerable.Range(0, restored.Faces.Length).Where(j => cancelled.SourceFaces[j] == new BrepFaceId(100 + i)).ToArray();
            await Assert.That(faces.Length).IsEqualTo((int)expected[3 * i]);
            var loops = 0;
            var area = 0d;
            foreach (var j in faces)
            {
                var face = restored.GetFace(new(j));
                var domain = face.Surface.ActiveSurfaceBounds;
                await Assert.That(face.Surface.TryEvaluateNormal(domain.U.Evaluate(.5), domain.V.Evaluate(.5), out var normal)).IsTrue();
                if (face.FirstSideIsReversed)
                    normal = normal.Scale(-1);
                await Assert.That(normal.Z).IsEqualTo(i == 0 ? 1d : -1d).Within(1e-12);
                await Assert.That(face.MassAttribute).IsEqualTo(source[i].GetFace(new(0)).MassAttribute);
                loops += face.Loops.Length;
                area += restored.GetFaceArea(new(j), 1e-8);
            }
            await Assert.That(loops).IsEqualTo((int)expected[3 * i + 1]);
            await Assert.That(area).IsEqualTo(expected[3 * i + 2]).Within(2e-6);
        }
        if (key.EndsWith("-disks", StringComparison.Ordinal))
            await Assert.That(restored.ReadPlanarSheetProfiles(Frame3d.Identity).Regions.SelectMany(region => region.Outer.Segments)
                .All(segment => segment is ProfileArc)).IsTrue();
    }

    [Test]
    [Arguments(false, true)]
    [Arguments(true, false)]
    public async Task Should_leave_equal_source_or_equal_orientation_patches_intact(bool opposed, bool distinctSources)
    {
        var rectangle = Rectangle(0, 0, 6, 4);
        var body = BrepStitcher.Compose([rectangle, rectangle]);

        var result = body.CancelOppositePlanarPatches([new(new(new(0), false), new(4)), new(new(new(1), opposed),
            new(distinctSources ? 5 : 4))], Tolerance);

        await Assert.That(result.Body.Faces.Length).IsEqualTo(2);
        await Assert.That(result.Body.GetFace(new(1)).FirstSideIsReversed).IsEqualTo(opposed);
    }

    [Test]
    [Arguments(1073741824d, 0d, 0)]
    [Arguments(1073741824d, 0.00000095367431640625, 2)]
    [Arguments(0d, .00000001, 2)]
    public async Task Should_use_both_the_roundoff_and_boolean_plane_distance_bounds(double z, double gap, int expected)
    {
        var rectangle = Rectangle(0, 0, 6, 4, z);
        var body = BrepStitcher.Compose([rectangle, Rectangle(0, 0, 6, 4, z + gap)]);

        var result = body.CancelOppositePlanarPatches([new(new(new(0), false), new(0)), new(new(new(1), true), new(1))], Tolerance);

        await Assert.That(result.Body.Faces.Length).IsEqualTo(expected);
    }

    [Test]
    public async Task Should_keep_each_remainder_on_its_own_support_within_the_roundoff_band()
    {
        const double level = 1073741824;
        const double gap = 0.00000095367431640625;
        var body = BrepStitcher.Compose([Rectangle(0, 0, 6, 4, level), Rectangle(3, 0, 6, 4, level + gap)]);

        var (remaining, _) = body.CancelOppositePlanarPatches([new(new(new(0), false), new(0)),
            new(new(new(1), true), new(1))], 1e-6);

        await Assert.That(remaining.Faces.Length).IsEqualTo(2);
        await Assert.That(remaining.GetFace(new(0)).Plane!.Origin.Z).IsEqualTo(level);
        await Assert.That(remaining.GetFace(new(1)).Plane!.Origin.Z).IsEqualTo(level + gap);
        await Assert.That(remaining.GetFaceArea(new(0))).IsEqualTo(12).Within(1e-8);
        await Assert.That(remaining.GetFaceArea(new(1))).IsEqualTo(12).Within(1e-8);
    }

    [Test]
    public async Task Should_honor_cancellation_and_reject_duplicate_faces()
    {
        var sheet = Rectangle(0, 0, 6, 4);
        var patch = new PlanarOffsetPatch(new(new(0), false), new(0));
        await Assert.That(() => sheet.CancelOppositePlanarPatches([patch, patch])).Throws<ArgumentException>();
        await Assert.That(() => sheet.CancelOppositePlanarPatches([patch], cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static Brep[] ReadCase(string key) => key switch
    {
        "partial" => [Rectangle(0, 0, 6, 4), Rectangle(3, 1, 5, 4)],
        "identical" => [Rectangle(0, 0, 6, 4), Rectangle(0, 0, 6, 4)],
        "hole" => [Rectangle(0, 0, 6, 4), Rectangle(2, 1, 2, 2)],
        "split" => [Rectangle(0, 0, 6, 4), Rectangle(2, -1, 2, 6)],
        "disjoint" => [Rectangle(0, 0, 6, 4), Rectangle(7, 0, 2, 4)],
        "touching" => [Rectangle(0, 0, 6, 4), Rectangle(6, 0, 2, 4)],
        "concentric-disks" => [Disk(0, 3), Disk(0, 1)],
        "crossing-disks" => [Disk(0, 3), Disk(2, 3)],
        "ordered-pairs" => [Rectangle(0, 0, 6, 4), Rectangle(1, -1, 2, 6), Rectangle(3, -1, 2, 6)],
        _ => throw new ArgumentException("Unknown planar cancellation fixture.", nameof(key)),
    };

    private static Brep Rectangle(double x, double y, double width, double height, double z = 0) =>
        BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(x, y, z)), width, height);

    private static Brep Disk(double x, double radius) =>
        BrepPrimitives.CreatePlanarCircle(Frame3d.Identity.Translate(new(x, 0, 0)), radius);
}
