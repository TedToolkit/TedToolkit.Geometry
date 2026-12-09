// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts open-shell face uses from solidcore-convert/src/brep.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class CompactOpenSheetConversionTests
{
    /// <summary>Completes the portable sheet with opposite uses in its existing shell and retains its authored first use.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_expand_a_valid_compact_open_shell(bool faceReversed, bool shellReversed)
    {
        var source = PlanarSheet();
        var compact = source with
        {
            Shells = [source.Shells[0] with { Faces = [new(0, faceReversed)] }],
            Regions = [source.Regions[0] with { Shells = [new(0, shellReversed)] }],
        };
        compact.ValidateTopology(requireMatchingTrimParameters: true);
        var expectedFirst = new BrepFaceUse(new(0), faceReversed ^ shellReversed);
        var expectedSecond = expectedFirst with { IsReversed = !expectedFirst.IsReversed };
        foreach (var body in new[] { BrepConverter.ToKernel(compact), BrepConverter.ToKernel(compact, validateTopology: true) })
        {
            await Assert.That((body.Regions.Length, body.Shells.Length, body.Faces.Length, body.Edges.Length, body.Vertices.Length))
                .IsEqualTo((1, 1, 1, 4, 4));
            await Assert.That(body.Shells[0].Faces.Length).IsEqualTo(2);
            await Assert.That(body.Shells[0].Faces[0]).IsEqualTo(expectedFirst);
            await Assert.That(body.Shells[0].Faces[1]).IsEqualTo(expectedSecond);
            await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            var authoredLoop = compact.Loops.Single();
            var actualLoop = body.GetLoop(new(0));
            for (var i = 0; i < authoredLoop.Trims.Length; i++)
            {
                var trim = authoredLoop.Trims[i];
                var actual = actualLoop.Edges[i];
                await Assert.That(actual.Edge.Index).IsEqualTo(trim.Edge!.Value);
                await Assert.That(actual.IsReversed).IsEqualTo(trim.IsReversed);
                await Assert.That(body.GetRadialEdgeUses(actual.Edge).Length).IsEqualTo(1);
            }
        }

        await Assert.That(compact.Shells[0].Faces.Single()).IsEqualTo(new FaceUseRecord(0, faceReversed));
        await Assert.That(compact.Regions[0].Shells.Single()).IsEqualTo(new ShellUseRecord(0, shellReversed));
    }

    /// <summary>Retains the compact portable side through kernel inspection, copies, and orientation-preserving ownership edits.</summary>
    [Test]
    public async Task Should_round_trip_compact_ownership_across_the_kernel()
    {
        var source = PlanarSheet();
        var compact = source with { Shells = [source.Shells[0] with { Faces = [new(0, true)] }] };
        var kernel = BrepConverter.ToKernel(compact, validateTopology: true);
        var expected = JsonSerializer.Serialize(compact);
        foreach (var body in new[] { kernel, kernel.Copy(), BrepStitcher.KeepFaces(kernel, [true], keepRadialOrder: true) })
        {
            await Assert.That(body.Shells[0].Faces.Length).IsEqualTo(2);
            await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(expected);
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(expected);
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithOrder(body, splitTouchingSolids: false).Record))
                .IsEqualTo(expected);
        }

        foreach (var body in new[]
        {
            kernel.Translate(new(10, 0, 0)),
            kernel.Scale(new(-1, 1, 1)),
            kernel.ReverseSheetOrientation(),
            BrepStitcher.FlipFaces(kernel, [new(0)]),
        })
        {
            var record = BrepConverter.ToRecordWithRadialUses(body);
            record.ValidateTopology();
            var front = body.Shells[0].Faces[0];
            await Assert.That(body.Shells[0].Faces.Length).IsEqualTo(2);
            await Assert.That(record.Shells.Single().Faces.Single()).IsEqualTo(new FaceUseRecord(front.Face.Index, front.IsReversed));
        }

        var composed = BrepStitcher.Compose([kernel, kernel.Translate(new(10, 0, 0))]);
        var composedRecord = BrepConverter.ToRecordWithRadialUses(composed);
        await Assert.That(composed.Shells.Length).IsEqualTo(2);
        for (var i = 0; i < composed.Shells.Length; i++)
        {
            await Assert.That(composed.Shells[i].Faces.Length).IsEqualTo(2);
            await Assert.That(composedRecord.Shells[i].Faces.Single()).IsEqualTo(new FaceUseRecord(i, true));
        }

        var filtered = BrepStitcher.KeepFaces(composed, [false, true], keepRadialOrder: true);
        await Assert.That(filtered.Shells[0].Faces.Length).IsEqualTo(2);
        var filteredRecord = BrepConverter.ToRecordWithRadialUses(filtered);
        await Assert.That(filteredRecord.Shells.Single().Faces.Single()).IsEqualTo(new FaceUseRecord(0, true));
        filteredRecord.ValidateTopology();

        var newShell = new BrepShell(new(0), kernel.Shells[0].Faces.ToArray());
        var explicitBody = new Brep(kernel.Vertices.ToArray(), kernel.Edges.ToArray(), kernel.Loops.ToArray(), kernel.Faces.ToArray(),
            [newShell], kernel.Regions.ToArray());
        await Assert.That(BrepConverter.ToRecord(explicitBody).Shells.Single().Faces.Length).IsEqualTo(2);
    }

    /// <summary>Keeps authored face sides when a sheet is already paired, including sides stored in separate shells.</summary>
    [Test]
    public async Task Should_preserve_existing_open_sheet_face_owners()
    {
        var source = PlanarSheet();
        var sameShell = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(sameShell.Shells[0].Faces.Length).IsEqualTo(2);
        for (var i = 0; i < source.Shells[0].Faces.Length; i++)
            await Assert.That(sameShell.Shells[0].Faces[i].IsReversed).IsEqualTo(source.Shells[0].Faces[i].IsReversed);

        var separate = source with
        {
            Shells = [new([new(0, false)], []), new([new(0, true)], [])],
            Regions = [new(true, false, [new(0, false), new(1, false)])],
        };
        var separateShells = BrepConverter.ToKernel(separate, validateTopology: true);
        await Assert.That(separateShells.Shells.Length).IsEqualTo(2);
        await Assert.That(separateShells.Shells[0].Faces.ToArray().Single()).IsEqualTo(new BrepFaceUse(new(0), false));
        await Assert.That(separateShells.Shells[1].Faces.ToArray().Single()).IsEqualTo(new BrepFaceUse(new(0), true));
        await Assert.That(BrepConverter.ToRecordWithRadialUses(sameShell).Shells.Single().Faces.Length).IsEqualTo(2);
        var splitRecord = BrepConverter.ToRecordWithRadialUses(separateShells);
        for (var i = 0; i < splitRecord.Shells.Length; i++)
            await Assert.That(splitRecord.Shells[i].Faces.Single()).IsEqualTo(separate.Shells[i].Faces.Single());
    }

    /// <summary>Completes a compact face beside an explicitly split pair without moving either authored side.</summary>
    [Test]
    public async Task Should_expand_only_the_compact_face_in_a_mixed_open_shell()
    {
        var surface = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 2, 0), new(3, 0, 0), new(3, 2, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var grid = BrepPrimitives.CreateSplineSheetGrid(surface, [.5], []);
        var source = BrepConverter.ToRecordWithRadialUses(grid);
        var mixed = source with
        {
            Shells = [new([new(0, true), new(1, false)], []), new([new(1, true)], [])],
            Regions = [new(true, false, [new(0, false), new(1, false)])],
        };
        mixed.ValidateTopology();
        BrepFaceUse[] first = [new(new(0), true), new(new(1), false), new(new(0), false)];
        BrepFaceUse other = new(new(1), true);
        foreach (var body in new[] { BrepConverter.ToKernel(mixed), BrepConverter.ToKernel(mixed, validateTopology: true) })
        {
            await Assert.That(body.Shells.Length).IsEqualTo(2);
            await Assert.That(body.Shells[0].Faces.ToArray().SequenceEqual(first)).IsTrue();
            await Assert.That(body.Shells[1].Faces.ToArray().Single()).IsEqualTo(other);
            await Assert.That(body.CheckTopology()).IsEmpty();
            var output = BrepConverter.ToRecordWithRadialUses(body);
            for (var shell = 0; shell < mixed.Shells.Length; shell++)
                await Assert.That(output.Shells[shell].Faces.SequenceEqual(mixed.Shells[shell].Faces)).IsTrue();
            for (var edge = 0; edge < grid.Edges.Length; edge++)
                await Assert.That(body.GetRadialEdgeUses(new(edge)).SequenceEqual(grid.GetRadialEdgeUses(new(edge)))).IsTrue();
        }
    }

    /// <summary>Leaves invalid compact shells visible to Kernel diagnostics during default conversion.</summary>
    [Test]
    public async Task Should_preserve_invalid_default_imports_and_require_valid_topology_when_requested()
    {
        var source = PlanarSheet();
        var compact = source with
        {
            Shells = [source.Shells[0] with { Faces = [new(0, false)] }],
            Edges = [.. source.Edges.Select(edge => edge with { Uses = null })],
        };
        var loop = source.Loops.Single();
        var solid = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1));
        BrepRecord[] invalid =
        [
            compact with { Loops = [loop with { Trims = loop.Trims.RemoveAt(1) }] },
            compact with { Regions = [new(false, false, [new(0, false)])] },
            solid with { Regions = [solid.Regions[0]] },
        ];
        foreach (var record in invalid)
        {
            var body = BrepConverter.ToKernel(record, validateTopology: false);
            await Assert.That(body.Shells[0].Faces.Length).IsEqualTo(record.Shells[0].Faces.Length);
            var validation = body.CheckBrep(BrepValidationLevel.Full);
            await Assert.That(validation.IsValid).IsFalse();
            await Assert.That(validation.GeometryChecked).IsFalse();
            Func<Brep> import = () => BrepConverter.ToKernel(record, validateTopology: true);
            await Assert.That(import).Throws<ArgumentException>();
        }
    }

    private static BrepRecord PlanarSheet() =>
        BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 3));
}