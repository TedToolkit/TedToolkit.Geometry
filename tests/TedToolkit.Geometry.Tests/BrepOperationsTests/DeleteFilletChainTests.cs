// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class DeleteFilletChainTests
{
    private const double Tolerance = 1e-7;
    private const double FirstBandZone = 2e-8;
    private const double SecondBandZone = 3e-8;

    /// <summary>Verifies selection priority, argument failures, and refusal of a valid selection without a chain.</summary>
    [Test]
    public async Task Should_return_before_validation_for_short_selections_and_check_larger_selections()
    {
        var unreadable = new BrepRecord(-1, [], [], [], [], [], []);
        await Assert.That(BrepOperations.DeleteFilletChain(unreadable, [], double.NaN)).IsNull();
        await Assert.That(BrepOperations.DeleteFilletChain(unreadable, [new(-1)], double.NaN)).IsNull();
        await Assert.That(BrepOperations.DeleteFilletChain(unreadable, [new(-1)])).IsNull();

        var box = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4));
        var snapshot = JsonSerializer.Serialize(box);
        var duplicate = await Assert.That(() => BrepOperations.DeleteFilletChain(box, [new(0), new(0)], Tolerance))
            .Throws<ArgumentException>();
        await Assert.That(duplicate?.ParamName).IsEqualTo("faces");
        var invalid = await Assert.That(() => BrepOperations.DeleteFilletChain(box, [new(0), new(box.Faces.Length)], Tolerance))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(invalid?.ParamName).IsEqualTo("faces");
        var tolerance = await Assert.That(() => BrepOperations.DeleteFilletChain(box, [new(0), new(1)], 0))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(tolerance?.ParamName).IsEqualTo("tolerance");
        await Assert.That(BrepOperations.DeleteFilletChain(box, [new(0), new(1)])).IsNull();
        var noTolerance = await Assert.That(() => BrepOperations.DeleteFilletChain(box with { Tolerance = 0 },
                [new(0), new(1)]))
            .Throws<ArgumentException>();
        await Assert.That(noTolerance?.ParamName).IsEqualTo("body");
        await Assert.That(JsonSerializer.Serialize(box)).IsEqualTo(snapshot);
    }

    /// <summary>Verifies canonical source IDs and the effect of changing a fillet loop's natural start.</summary>
    [Test]
    public async Task Should_report_the_retained_native_rail_for_each_crest_in_record_order()
    {
        // Reconstructs the rounded hemisphere from SolidCore fillet_removal_check.rs.
        var (input, bands) = CreateSplitRound();
        // The frozen production-clock probe identifies the raw natural trim order.
        await Assert.That(bands.AsSpan().SequenceEqual([new BrepFaceId(1), new BrepFaceId(3)])).IsTrue();
        await Assert.That(ReadBandEdges(input, bands[0]).AsSpan().SequenceEqual([4, 0, 5, 6])).IsTrue();
        await Assert.That(ReadBandEdges(input, bands[1]).AsSpan().SequenceEqual([3, 0, 2, 6])).IsTrue();
        var expectedFaces = input.Regions.SelectMany(region => region.Shells)
            .SelectMany(use => input.Shells[use.Shell].Faces)
            .Select(use => new BrepFaceId(use.Face)).Where(id => !bands.Contains(id)).Distinct().ToArray();

        var edges = input.Edges;
        edges = edges.SetItem(4, edges[4] with { Tolerance = 4 * Tolerance });
        edges = edges.SetItem(5, edges[5] with { Tolerance = FirstBandZone });
        edges = edges.SetItem(3, edges[3] with { Tolerance = 4 * Tolerance });
        edges = edges.SetItem(2, edges[2] with { Tolerance = SecondBandZone });
        const double smallFaceZone = 1e-20;
        var faces = input.Faces.SetItem(bands[0].Index, input.Faces[bands[0].Index] with { Tolerance = smallFaceZone });
        faces = faces.SetItem(bands[1].Index, input.Faces[bands[1].Index] with { Tolerance = Tolerance });
        input = input with { Edges = edges, Faces = faces };
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var before = JsonSerializer.Serialize(input);

        // Band::read begins at the first selected transverse edge in the natural loop.
        // remove_chain retains the following rail ID, independent of the selected face order.
        var normal = BrepOperations.DeleteFilletChain(input, [bands[1], bands[0]], Tolerance)
            ?? throw new InvalidOperationException("The two selected toroidal bands did not form a removable chain.");
        await CheckSources(normal, 5);
        var defaulted = BrepOperations.DeleteFilletChain(input, bands)
            ?? throw new InvalidOperationException("The larger authored face tolerance should certify the continuation.");
        await Assert.That(JsonSerializer.Serialize(defaulted)).IsEqualTo(JsonSerializer.Serialize(normal));

        var bothSmall = input with { Faces = input.Faces.SetItem(bands[1].Index,
            input.Faces[bands[1].Index] with { Tolerance = smallFaceZone }) };
        await Assert.That(BrepOperations.DeleteFilletChain(bothSmall, bands)).IsNull();
        var rotated = RotateBandLoop(input, bands[0], 3);
        await Assert.That(ReadBandEdges(rotated, bands[0]).AsSpan().SequenceEqual([6, 4, 0, 5])).IsTrue();
        rotated.ValidateTopology(requireMatchingTrimParameters: true);
        var rotatedBefore = JsonSerializer.Serialize(rotated);
        var shifted = BrepOperations.DeleteFilletChain(rotated, bands, Tolerance)
            ?? throw new InvalidOperationException("Changing the loop start changed the geometry selected for removal.");
        await CheckSources(shifted, 4);
        await Assert.That(JsonSerializer.Serialize(shifted.Body)).IsEqualTo(JsonSerializer.Serialize(normal.Body));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        await Assert.That(JsonSerializer.Serialize(rotated)).IsEqualTo(rotatedBefore);

        var withoutUses = rotated with
        {
            Edges = [.. rotated.Edges.Select(edge => edge with { Uses = null })],
            Faces = rotated.Faces.SetItem(bands[1].Index, rotated.Faces[bands[1].Index] with { Tolerance = 0 }),
            Tolerance = Tolerance,
        };
        var inferred = BrepOperations.DeleteFilletChain(withoutUses, bands)
            ?? throw new InvalidOperationException("A zero face zone should use the body tolerance.");
        await Assert.That(inferred.FaceSources.AsSpan().SequenceEqual(shifted.FaceSources.AsSpan())).IsTrue();
        await Assert.That(inferred.EdgeSources.SequenceEqual(shifted.EdgeSources)).IsTrue();

        var result = BrepConverter.ToKernel(normal.Body, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(250 * Math.PI / 3).Within(Tolerance);

        async Task CheckSources(BrepRemovedFilletChainRecordResult removal, int expectedFirst)
        {
            var output = removal.Body;
            output.ValidateTopology(requireMatchingTrimParameters: true);
            await Assert.That((output.Faces.Length, output.Edges.Length, output.Vertices.Length)).IsEqualTo((2, 3, 3));
            await Assert.That(removal.FaceSources.AsSpan().SequenceEqual(expectedFaces)).IsTrue();
            var canonical = output.CreateCanonicalPart();
            await Assert.That(canonical.SourceFaces.AsSpan().SequenceEqual([0, 1])).IsTrue();
            await Assert.That(canonical.SourceEdges.AsSpan().SequenceEqual([0, 1, 2])).IsTrue();
            var firstCrest = Enumerable.Range(0, output.Edges.Length).Single(index => output.Edges[index].Tolerance == FirstBandZone);
            var secondCrest = Enumerable.Range(0, output.Edges.Length).Single(index => output.Edges[index].Tolerance == SecondBandZone);
            var meridian = Enumerable.Range(0, output.Edges.Length).Single(index => index != firstCrest && index != secondCrest);
            await Assert.That(removal.EdgeSources.Length).IsEqualTo(3);
            await Assert.That(removal.EdgeSources[firstCrest]).IsEqualTo(new BrepEdgeId(expectedFirst));
            await Assert.That(removal.EdgeSources[secondCrest]).IsEqualTo(new BrepEdgeId(2));
            await Assert.That(removal.EdgeSources[meridian]).IsEqualTo(new BrepEdgeId(1));
        }
    }

    private static (BrepRecord Record, BrepFaceId[] Bands) CreateSplitRound()
    {
        var major = Math.Sqrt(15);
        var latitude = Math.Asin(.25);
        if (!Frame3d.TryCreate(default, new(1, 0, 0), new(0, 0, 1), out var meridian))
            throw new InvalidOperationException("The radial profile frame is unavailable.");
        var rollingCircle = new Circle3d(meridian.Translate(new(major, 0, 1)), 1);
        var hemisphere = new Circle3d(meridian, 5);
        BSplineCurve[] profile =
        [
            new LineSegment3d(default, new(major, 0, 0)).ToBSplineCurve(),
            new CircularArc3d(rollingCircle, -Math.PI / 2, latitude).ToBSplineCurve(),
            new CircularArc3d(hemisphere, latitude, Math.PI / 2).ToBSplineCurve(),
            new LineSegment3d(new(0, 0, 5), default).ToBSplineCurve(),
        ];
        var body = BrepPrimitives.CreateRotationalSweep(profile, default, new(0, 0, 1), 360);
        var torus = new TorusSurface3d(Frame3d.Identity.Translate(new(0, 0, 1)), major, 1);
        var cutter = new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, 1));
        var split = body.SplitFaces(FindBands(body), [(cutter, new Bounds2d(-6, -1, 6, 6))])
            ?? throw new InvalidOperationException("The meridian did not divide the toroidal round.");
        return (BrepConverter.ToRecordWithRadialUses(split.Body), FindBands(split.Body));

        BrepFaceId[] FindBands(Brep value) => Enumerable.Range(0, value.Faces.Length).Select(index => new BrepFaceId(index))
            .Where(id => value.GetFace(id).Plane is null && value.GetFace(id).Surface.LiesOnAnalyticSupport(torus)).ToArray();
    }

    private static int[] ReadBandEdges(BrepRecord body, BrepFaceId band) =>
        body.Loops[body.Faces[band.Index].Loops.Single()].Trims.Select(trim => trim.Edge!.Value).ToArray();

    private static BrepRecord RotateBandLoop(BrepRecord body, BrepFaceId band, int offset)
    {
        var loopId = body.Faces[band.Index].Loops.Single();
        var loop = body.Loops[loopId];
        var count = loop.Trims.Length;
        var rotated = loop with { Trims = [.. loop.Trims.Skip(offset), .. loop.Trims.Take(offset)] };
        return body with
        {
            Loops = body.Loops.SetItem(loopId, rotated),
            Edges = [.. body.Edges.Select(edge => edge.Uses is { } uses ? edge with
            {
                Uses = [.. uses.Select(use => use.Face == band.Index && use.LoopIndex == 0
                    ? use with { TrimIndex = (use.TrimIndex + count - offset) % count }
                    : use)]
            } : edge)],
        };
    }
}
