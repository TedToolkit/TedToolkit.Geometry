// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/edge_contacts_tests.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepEdgeContactTests
{
    private const double Tolerance = 1e-6;
    private static readonly Vector3d Up = new(0, 0, 1);
    private static readonly Vector3d IntoCorner = new(0, 1, 1);
    private static readonly LineSegment3d Corner = new(new(-60, 10, 0), new(60, 10, 0));

    [Test]
    [Arguments("tee")]
    [Arguments("tee-reversed")]
    [Arguments("tee-gap")]
    [Arguments("tee-overlap")]
    [Arguments("tee-beyond-reach")]
    [Arguments("narrow-bar")]
    [Arguments("narrow-slot")]
    [Arguments("leaning")]
    [Arguments("lap-down")]
    [Arguments("lap-up")]
    [Arguments("wall")]
    public async Task Should_match_pinned_inside_corner_runs_and_record_indices(string key)
    {
        var (source, receiver, reach) = CornerBodies(key);
        var edgeRecord = BrepConverter.ToRecord(source);
        var faceRecord = BrepConverter.ToRecord(receiver);
        var sides = BrepOperations.GetPlanarSideEdges(edgeRecord, Tolerance);
        await Assert.That(sides.Length).IsEqualTo(12);
        var contacts = BrepOperations.FindEdgesOnFaces(faceRecord, sides, reach, Tolerance);
        await CompareUnordered(key, contacts.Select(contact => ContactValues(contact.Run)), 11);

        var received = BrepConverter.ToKernel(faceRecord);
        foreach (var contact in contacts)
        {
            var side = sides.Single(candidate => candidate.Edge == contact.Edge);
            await Assert.That(contact.Edge.Index).IsLessThan(edgeRecord.Edges.Length);
            await Assert.That(contact.AgainstFace != contact.RisingFace).IsTrue();
            await Assert.That(contact.AgainstFace == side.FirstSide.Face || contact.AgainstFace == side.SecondSide.Face).IsTrue();
            await Assert.That(contact.RisingFace == side.FirstSide.Face || contact.RisingFace == side.SecondSide.Face).IsTrue();
            await Assert.That(contact.ReceivingFace.Index).IsLessThan(faceRecord.Faces.Length);
            var witness = received.ClosestPointOnFace(contact.ReceivingFace, contact.Run.Segment.Evaluate(.5));
            await Assert.That(witness.HasValue).IsTrue();
            await Assert.That(witness!.Value.Distance).IsEqualTo(Math.Abs((contact.Run.StartGap + contact.Run.EndGap) / 2))
                .Within(Tolerance);
        }
    }

    [Test]
    public async Task Should_match_pinned_candidate_frames_and_omit_sheet_borders()
    {
        var body = Box(0, 0, 0, 1, 2, 3);
        var sides = Sides(body);
        await CompareUnordered("candidate-box", sides.SelectMany(side => new[]
            { CandidateValues(side.Segment, side.FirstSide), CandidateValues(side.Segment, side.SecondSide) }), 12);
        var sphere = BrepConverter.ToRecord(BrepPrimitives.CreateSphere(Frame3d.Identity, 1));
        await Assert.That(BrepOperations.GetPlanarSideEdges(sphere).Length).IsEqualTo((int)(await Native("candidate-sphere"))[0]);
        var face = body.GetFace(new(0));
        var sheet = BrepPrimitives.CreateSurfaceSheet(face.Surface);
        await Assert.That(Sides(sheet).Length).IsEqualTo(0);
    }

    [Test]
    [Arguments("lap")]
    [Arguments("lap-reversed")]
    [Arguments("butt")]
    [Arguments("butt-beyond-reach")]
    [Arguments("butt-raised")]
    [Arguments("tee-flush")]
    [Arguments("reach-one-sided")]
    [Arguments("reach-one-sided-reversed")]
    [Arguments("reach-angled")]
    [Arguments("reach-angled-reversed")]
    [Arguments("flush-coplanar")]
    [Arguments("flush-tilted")]
    public async Task Should_match_pinned_flush_runs_and_preserve_pair_membership_when_swapped(string key)
    {
        var (a, b, reach) = FlushInputs(key);
        var contacts = BrepOperations.FindFlushEdgeContacts(a, b, reach, Tolerance);
        await CompareUnordered(key, contacts.Select(contact => ContactValues(contact.Run)), 11);
        var swapped = BrepOperations.FindFlushEdgeContacts(b, a, reach, Tolerance);
        await Assert.That(swapped.Length).IsEqualTo(contacts.Length);
        foreach (var contact in contacts)
            await Assert.That(swapped.Any(reverse => reverse.FirstEdge == contact.SecondEdge &&
                reverse.SecondEdge == contact.FirstEdge && reverse.FirstFlushFace == contact.SecondFlushFace &&
                reverse.SecondFlushFace == contact.FirstFlushFace)).IsTrue();
    }

    [Test]
    [Arguments("block-corner")]
    [Arguments("block-corner-huge-air")]
    [Arguments("clear-back")]
    [Arguments("block-cover")]
    [Arguments("clear-sphere")]
    [Arguments("block-sliver")]
    [Arguments("clear-sliver")]
    [Arguments("block-large-corner")]
    [Arguments("block-sphere")]
    public async Task Should_match_pinned_unobstructed_stretches_and_interpolate_the_gap(string key)
    {
        var (blocker, line, air, tolerance) = BlockerInputs(key);
        var run = new BrepContactRun(line, 1, 3, air);
        var contacts = BrepOperations.FindOpenContactStretches(BrepConverter.ToRecord(blocker), run, tolerance);
        var observation = await Native(key);
        var actual = contacts.SelectMany(contact => new[] { contact.Parameters.Min, contact.Parameters.Max,
            contact.Run.Segment.Start.X, contact.Run.Segment.Start.Y, contact.Run.Segment.Start.Z,
            contact.Run.Segment.End.X, contact.Run.Segment.End.Y, contact.Run.Segment.End.Z,
            contact.Run.StartGap, contact.Run.EndGap }).ToArray();
        await Assert.That(actual.Length).IsEqualTo(observation.Length).Because(key);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(observation[i]).Within(Tolerance).Because($"{key} value {i}");
    }

    [Test]
    public async Task Should_refuse_invalid_record_queries()
    {
        var body = BrepConverter.ToRecord(Base());
        var sides = BrepOperations.GetPlanarSideEdges(body);
        await Assert.That(() => BrepOperations.GetPlanarSideEdges(body, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.FindEdgesOnFaces(body, sides, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(BrepOperations.FindFlushEdgeContacts(sides, sides, double.NaN).Length).IsEqualTo(0);
        await Assert.That(() => BrepOperations.FindOpenContactStretches(body, new(Corner, 0, 0, Up), 0))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.FindOpenContactStretches(body, new(Corner, 0, 0, default)))
            .Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.FindOpenContactStretches(body, new(new(Corner.Start, Corner.Start), 0, 0, Up)))
            .Throws<ArgumentException>();
    }

    private static (Brep Edges, Brep Faces, double Reach) CornerBodies(string key)
    {
        const double c = .866_025_403_784_438_6;
        return key switch
        {
            "tee" => (Plate(0), Base(), 5),
            "tee-reversed" => (Base(), Plate(0), 5),
            "tee-gap" => (Plate(1), Base(), 5),
            "tee-overlap" => (Plate(-.3), Base(), 5),
            "tee-beyond-reach" => (Plate(1), Base(), .5),
            "narrow-bar" => (Box(0, -1, 1, 320, 2, 40), Box(4, -20, 0, 2, 40, 1), 5),
            "narrow-slot" => (Box(-20, -4, 0, 40, 8, 40),
                Brep.Boolean(Base(), Box(.3, -10, -6, .6, 20, 7), BrepBooleanOperation.Difference), 5),
            "leaning" => (Box(-20, 0, 0, 40, 8, 40).Transform(new(default, new(1, 0, 0), new(0, c, .5), new(0, -.5, c))),
                Base(), 1),
            "lap-down" => (Upper(), Lower(), 5),
            "lap-up" => (Lower(), Upper(), 5),
            "wall" => (Box(-60, 0, 0, 120, 10, 80), Box(-60, -60, -10, 120, 120, 10), 5),
            _ => throw new ArgumentException("Unrecognized corner fixture.", nameof(key)),
        };
    }

    private static (BrepPlanarSideEdge[] First, BrepPlanarSideEdge[] Second, double Reach) FlushInputs(string key)
    {
        var left = new LineSegment3d(default, new(10, 0, 0));
        var a = Side(1, left, new(0, 1, 0), Up);
        var b = Side(2, new(new(0, 1, 0), new(10, 2, 0)), new(0, -1, 0), Up);
        return key switch
        {
            "lap" => (Sides(Lower()), Sides(Upper()), 5),
            "lap-reversed" => (Sides(Upper()), Sides(Lower()), 5),
            "butt" => (Sides(Left()), Sides(Right(0)), 5),
            "butt-beyond-reach" => (Sides(Left()), Sides(Right(0)), 1.5),
            "butt-raised" => (Sides(Left()), Sides(Right(1)), 5),
            "tee-flush" => (Sides(Base()), Sides(Plate(0)), 5),
            "reach-one-sided" => ([a], [b], 1.995),
            "reach-one-sided-reversed" => ([b], [a], 1.995),
            "reach-angled" => ([a], [b], 2.5),
            "reach-angled-reversed" => ([b], [a], 2.5),
            "flush-coplanar" => ([a], [Side(2, left, new(0, -1, 0), Up)], 5),
            "flush-tilted" => ([a], [Side(2, left, new(0, -1, 0), new(0, .173_648_177_666_930_3, .984_807_753_012_208))], 5),
            _ => throw new ArgumentException("Unrecognized flush fixture.", nameof(key)),
        };
    }

    private static (Brep Body, LineSegment3d Line, Vector3d Air, double Tolerance) BlockerInputs(string key) => key switch
    {
        "block-corner" => (Upright(), Corner, IntoCorner, Tolerance),
        "block-corner-huge-air" => (Upright(), Corner, new(0, 1e200, 1e200), Tolerance),
        "clear-back" => (Upright(), new(new(-60, 0, 0), new(60, 0, 0)), IntoCorner, Tolerance),
        "block-cover" => (Box(40, 10, 5, 20, 10, 3), new(new(50, 0, 5), new(50, 40, 5)), Up, Tolerance),
        "clear-sphere" => (BrepPrimitives.CreateSphere(Frame3d.Identity, 1), new(new(-10, 1.005, -.1), new(10, 1.005, -.1)), Up, .01),
        "block-sliver" => (Box(0, 10, 0, 1e-4, 10, 10), Corner, IntoCorner, .001),
        "clear-sliver" => (Box(0, 10.01, 0, 1e-4, 10, 10), Corner, IntoCorner, .001),
        "block-large-corner" => (Box(-.5, 1e4, 0, 1, 3, 3), new(new(-1e6, 1e4, 0), new(1e6, 1e4, 0)), IntoCorner, 1),
        "block-sphere" => (BrepPrimitives.CreateSphere(Frame3d.Identity, 1), new(new(-2, 0, 0), new(2, 0, 0)), Up, Tolerance),
        _ => throw new ArgumentException("Unrecognized blocker fixture.", nameof(key)),
    };

    private static double[] ContactValues(BrepContactRun run)
    {
        var a = run.Segment.Start;
        var b = run.Segment.End;
        var g0 = run.StartGap;
        var g1 = run.EndGap;
        if (StartsAfterEnd(run.Segment))
            (a, b, g0, g1) = (b, a, g1, g0);
        return [a.X, a.Y, a.Z, b.X, b.Y, b.Z, g0, g1, run.AirDirection.X, run.AirDirection.Y, run.AirDirection.Z];
    }

    private static double[] CandidateValues(LineSegment3d line, BrepPlanarEdgeSide side)
    {
        var (a, b) = StartsAfterEnd(line) ? (line.End, line.Start) : (line.Start, line.End);
        return [a.X, a.Y, a.Z, b.X, b.Y, b.Z, side.Plane.Normal.X, side.Plane.Normal.Y, side.Plane.Normal.Z,
            side.Inward.X, side.Inward.Y, side.Inward.Z];
    }

    private static bool StartsAfterEnd(LineSegment3d line) =>
        (line.Start.X, line.Start.Y, line.Start.Z).CompareTo((line.End.X, line.End.Y, line.End.Z)) > 0;

    private static async Task CompareUnordered(string key, IEnumerable<double[]> actual, int width)
    {
        var expected = (await Native(key)).Chunk(width).ToList();
        var rows = actual.ToArray();
        await Assert.That(rows.Length).IsEqualTo(expected.Count).Because(key);
        foreach (var row in rows)
        {
            var i = expected.FindIndex(candidate => candidate.Zip(row).All(pair => Math.Abs(pair.First - pair.Second) <= Tolerance));
            await Assert.That(i).IsGreaterThanOrEqualTo(0).Because($"{key} observation [{string.Join(", ", row)}]");
            expected.RemoveAt(i);
        }
    }

    private static async Task<double[]> Native(string key) =>
        (await SolidCoreReference.ReadObservations("edge_contacts", "TEDTOOLKIT_EDGE_CONTACTS_REFERENCE"))[key];

    private static BrepPlanarSideEdge Side(int id, LineSegment3d line, Vector3d facing, Vector3d flush) =>
        new(new(id), line, new(new(2 * id), new(line.Start, facing), default), new(new(2 * id + 1), new(line.Start, flush), default));

    private static BrepPlanarSideEdge[] Sides(Brep body) => BrepOperations.GetPlanarSideEdges(BrepConverter.ToRecord(body), Tolerance);

    private static Brep Base() => Box(-30, -30, -5, 60, 60, 5);
    private static Brep Plate(double z) => Box(-4, -20, z, 8, 40, 40);
    private static Brep Lower() => Box(0, 0, 0, 60, 40, 3);
    private static Brep Upper() => Box(40, 0, 3, 60, 40, 3);
    private static Brep Left() => Box(0, 0, 0, 50, 40, 5);
    private static Brep Right(double z) => Box(52, 0, z, 48, 40, 5);
    private static Brep Upright() => Box(-5, 10, 0, 10, 40, 80);

    private static Brep Box(double x, double y, double z, double width, double depth, double height) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, y, z)), width, depth, height);
}
