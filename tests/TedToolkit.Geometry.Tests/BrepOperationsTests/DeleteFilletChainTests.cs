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
        var accepted = BrepOperations.TryDeleteFilletChainWithRefusal(box, [new(0), new(1)], out var absent, out var refusal);
        await Assert.That(accepted).IsFalse();
        await Assert.That(absent).IsNull();
        await Assert.That(refusal).IsNull();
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

    /// <summary>Names the rails when the newly made cap trim exceeds the available certificate budget.</summary>
    [Test]
    public async Task Should_report_a_missing_sharp_rail_trim_certificate_without_editing_the_input()
    {
        // Port the sub-roundoff rail budget from fillet_removal_check.rs::
        // a_sharp_rail_trim_without_a_certificate_restores_the_original_rails to the supported split hemisphere.
        var (input, bands) = CreateSplitRound();
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var cap = Enumerable.Range(0, source.Faces.Length).Select(index => new BrepFaceId(index)).Single(id =>
            source.GetFace(id).Surface.ControlPoints.ToArray().All(point => point.Z == 0));
        var bandEdges = ReadBandEdges(input, bands[0]);
        var otherBandEdges = ReadBandEdges(input, bands[1]);
        var capRail = source.GetFaceEdgeIds(cap).Single(edge => bandEdges.Contains(edge.Index));
        var oppositeRail = new BrepEdgeId(bandEdges.Single(index => index != capRail.Index && !otherBandEdges.Contains(index)));
        var looseEdges = input.Edges;
        foreach (var rail in bandEdges.Except(otherBandEdges).Concat(otherBandEdges.Except(bandEdges)))
            looseEdges = looseEdges.SetItem(rail, looseEdges[rail] with { Tolerance = Tolerance });
        var loose = input with { Edges = looseEdges };

        // Keep the existing rail within its measured tolerance, so refusal comes from the new trim's proof.
        var sourceGap = 0d;
        foreach (var occurrence in source.GetRadialEdgeUses(capRail).ToArray())
        {
            if (!source.TryGetMaximumEdgeFaceGap(occurrence, out var gap))
                throw new InvalidOperationException("The input rail must have a measured gap on each support.");
            sourceGap = Math.Max(sourceGap, gap.Target.Distance);
        }
        var tightBudget = Math.Max(Math.BitIncrement(1d) - 1d, Math.BitIncrement(sourceGap));
        var tightEdges = looseEdges.SetItem(capRail.Index, looseEdges[capRail.Index] with { Tolerance = tightBudget });
        var exactCapAccepts = BrepOperations.TryDeleteFilletChainWithRefusal(loose with { Edges = tightEdges }, bands,
            out var exactCapResult, out var exactCapRefusal, Tolerance);
        await Assert.That(exactCapAccepts).IsTrue();
        await Assert.That(exactCapResult).IsNotNull();
        await Assert.That(exactCapRefusal).IsNull();

        // The fourth control moves inside the original support plane. The source rails retain their spatial
        // geometry, while the retained cap's bilinear form now contributes to the new affine trim certificate.
        var capForm = (SplineSurfaceRecord)SurfaceConverter.ToRecord(source.GetFace(cap).NurbsForm);
        var first = capForm.Controls[0];
        var corner = capForm.Controls[3];
        var dx = corner.X - first.X;
        var dy = corner.Y - first.Y;
        var diagonal = double.Hypot(dx, dy);
        const double inPlaneShift = 1e-12;
        var moved = new Coordinate3(corner.X + inPlaneShift * dx / diagonal, corner.Y + inPlaneShift * dy / diagonal, corner.Z);
        var capFace = loose.Faces[cap.Index] with { Plane = null, Surface = capForm with { Controls = capForm.Controls.SetItem(3, moved) } };
        var perturbed = loose with { Faces = loose.Faces.SetItem(cap.Index, capFace) };
        var accepted = BrepOperations.TryDeleteFilletChainWithRefusal(perturbed, bands, out var removed, out var looseRefusal, Tolerance);
        await Assert.That(accepted).IsTrue();
        await Assert.That(removed).IsNotNull();
        await Assert.That(looseRefusal).IsNull();

        var tight = perturbed with { Edges = tightEdges };
        tight.ValidateTopology(requireMatchingTrimParameters: true);
        var snapshot = JsonSerializer.Serialize(tight);
        var tightSource = BrepConverter.ToKernel(tight, validateTopology: true);
        await Assert.That(tightSource.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(tightSource.CheckOutwardSolid().IsOutward).IsTrue();

        foreach (var selection in new[] { bands, bands.Reverse().ToArray() })
        {
            var rejected = BrepOperations.TryDeleteFilletChainWithRefusal(tight, selection, out var result, out var refusal, Tolerance);
            await Assert.That(rejected).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(refusal).IsEqualTo(new BrepFilletChainRailTrimRefusal(capRail, oppositeRail, tightBudget));
        }
        await Assert.That(BrepOperations.DeleteFilletChain(tight, bands, Tolerance)).IsNull();
        await Assert.That(JsonSerializer.Serialize(tight)).IsEqualTo(snapshot);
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
