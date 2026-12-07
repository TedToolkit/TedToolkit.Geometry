using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FrameGussetTests
{
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly FrameRecord Xy = new(default, X, Y);
    private static readonly FrameRecord Xz = new(default, X, new(0, 0, -1));
    private static readonly GussetDimensionsRecord Dimensions = new(14, 11, 4, 1, 2);
    private static readonly PlanarProfileLoopRecord FirstBoundary = Rectangle(-20, 0, 30, 20);
    private static readonly PlanarProfileLoopRecord SecondBoundary = Rectangle(-15, -30, 25, 0);

    [Test]
    public async Task Should_match_native_support_union_and_holes_after_record_roundtrip()
    {
        var native = await ReadNative();
        var originalFrames = Frames(Xy);
        var first = Make(originalFrames, new GussetSupportFaceRecord([Scramble(FirstBoundary)]));
        var split = Make(originalFrames, new GussetSupportFaceRecord([Scramble(Rectangle(-20, 0, 5, 20))]),
            new GussetSupportFaceRecord([Rectangle(12, 4, 14, 5), Scramble(Rectangle(5, 0, 30, 20))]));
        var serialized = JsonSerializer.Serialize(first);
        var restored = JsonSerializer.Deserialize<GussetSupportRecord>(serialized)!;
        var roundtrip = GussetConverter.ToKernel(restored, out var support) == GussetError.None &&
            JsonSerializer.Serialize(GussetConverter.ToRecord(support!)) == serialized;
        var sameFrames = first.Frames.Plane == originalFrames.Plane && first.Frames.Source == originalFrames.Source &&
            first.Frames.Tolerance == originalFrames.Tolerance &&
            first.Frames.ToSource.AsSpan().SequenceEqual(originalFrames.ToSource.AsSpan()) &&
            first.Frames.ToAuthor.AsSpan().SequenceEqual(originalFrames.ToAuthor.AsSpan());
        await SplineSpaceTests.Match([
            Flag(sameFrames), Flag(roundtrip),
            first.Regions.Length, Area(first), split.Regions.Length, split.Regions.Sum(region => region.Holes.Length), Area(split),
        ], native["support-material"], "exact support union");
        var material = PlanarProfileConverter.ToKernel(split.Regions[0]);
        await Assert.That(material.Outer.Contains(new(13, 4.5))).IsTrue();
        await Assert.That(material.Holes[0].Contains(new(13, 4.5))).IsTrue();
    }

    [Test]
    public async Task Should_match_native_open_or_empty_loops_and_support_limits()
    {
        var native = await ReadNative();
        var frames = Frames(Xy);
        var empty = new GussetSupportFaceRecord([]);
        var open = new GussetSupportFaceRecord([new(FirstBoundary.Segments.RemoveAt(3))]);
        var support = Make(frames, new GussetSupportFaceRecord([FirstBoundary]));
        await SplineSpaceTests.Match([
            Flag(GussetOperations.CreateSupport(frames, [], out _) != GussetError.None),
            Flag(GussetOperations.CreateSupport(frames, [empty], out _) != GussetError.None),
            Flag(GussetOperations.CreateSupport(frames, [open], out _) != GussetError.None),
            Flag(GussetOperations.CreateSupport(frames, Enumerable.Repeat(empty, 4097).ToArray(), out _) != GussetError.None),
            Flag(GussetOperations.CreateSupport(frames,
                [new([.. Enumerable.Repeat(new PlanarProfileLoopRecord([]), 4097)])], out _) != GussetError.None),
            Flag(GussetConverter.ToKernel(support with { Regions = [] }, out _) != GussetError.None),
            Flag(GussetConverter.ToKernel(support with { Frames = frames with { Tolerance = double.NaN } }, out _) != GussetError.None),
        ], native["support-refusals"], "support geometry limits");
        await Assert.That(GussetOperations.CreateSupport(frames, [open], out var refused)).IsEqualTo(GussetError.InvalidBoundary);
        await Assert.That(refused).IsNull();
    }

    [Test]
    public async Task Should_match_native_size_scaled_coplanarity_and_project_a_saved_pick()
    {
        var native = await ReadNative();
        var opposite = new FrameRecord(new(5, 3, 0), X, new(0, -1, 0));
        var tipped = Xy with { YAxis = new(0, Math.Cos(2e-5), Math.Sin(2e-5)) };
        var displaced = Xy with { Origin = new(0, 0, .01) };
        await SplineSpaceTests.Match([
            Flag(GussetOperations.SelectSupportPlane(null, opposite, 100, 1e-6, out var initial) == GussetError.None && initial == opposite),
            Flag(GussetOperations.SelectSupportPlane(Xy, opposite, 100, 1e-6, out var kept) == GussetError.None && kept == Xy),
            Flag(GussetOperations.SelectSupportPlane(Xy, displaced, 100, 1e-6, out _) == GussetError.NonCoplanarFaces),
            Flag(GussetOperations.SelectSupportPlane(Xy, tipped, 100, .001, out _) == GussetError.NonCoplanarFaces),
            Flag(GussetOperations.SelectSupportPlane(Xy, tipped, 1, .001, out _) == GussetError.None),
        ], native["same-plane"], "support plane choice");
        await SplineSpaceTests.Match(Values(GussetOperations.ProjectSupportPoint(Xy, new(1, 2, 8))),
            native["support-pick"], "projected support pick");
    }

    [Test]
    [Arguments("centered-gusset", 0d, 0d, GussetPlacementRecord.Center)]
    [Arguments("positive-gusset", 0d, 3d, GussetPlacementRecord.Positive)]
    [Arguments("translated-gusset", 5d, 0d, GussetPlacementRecord.Negative)]
    public async Task Should_match_native_exact_plate_and_extrude_it_as_a_closed_solid(
        string name, double sourceShift, double plateOffset, GussetPlacementRecord placement)
    {
        var native = await ReadNative();
        var a = Make(Frames(Xy), new GussetSupportFaceRecord([Scramble(FirstBoundary)]));
        var b = Make(Frames(Xz, sourceShift), new GussetSupportFaceRecord([SecondBoundary]));
        var result = GussetOperations.Prepare(a, b, Dimensions with { JointOffset = plateOffset }, placement, out var output);
        await Assert.That(result.Error).IsEqualTo(GussetError.None);
        var plate = output!;
        var region = PlanarProfileConverter.ToKernel(plate.Profile);
        var area = region.GetSignedArea().Value;
        await SplineSpaceTests.Match([.. Values(plate.Plane.Origin), .. Values(plate.Plane.XAxis), .. Values(plate.Plane.YAxis),
            plate.Start, plate.End, area, region.Outer.Segments.Length, .. Vertices(region)],
            native[name], name);
        var body = BrepConverter.ToKernel(PlanarProfileOperations.ExtrudeRegions([plate.Profile], plate.Plane, plate.Start, plate.End));
        await Assert.That(body.IsClosedManifold).IsTrue();
        await Assert.That(Math.Abs(body.GetVolume() - area * Dimensions.Thickness)).IsLessThan(1e-7);
    }

    [Test]
    public async Task Should_match_native_contact_strips_in_their_own_source_coordinates()
    {
        var native = await ReadNative();
        var a = Make(Frames(Xy), new GussetSupportFaceRecord([Scramble(FirstBoundary)]));
        var b = Make(Frames(Xz, 5), new GussetSupportFaceRecord([SecondBoundary]));
        await Assert.That(GussetConverter.ToKernel(a, out var first)).IsEqualTo(GussetError.None);
        await Assert.That(GussetConverter.ToKernel(b, out var second)).IsEqualTo(GussetError.None);
        await Assert.That(GussetGeometry3d.GetPlan(first!, second!, new(14, 11, 4, 1, 2), GussetPlacement.Negative, out var result))
            .IsEqualTo(GussetError.None);
        var plan = result!;
        await SplineSpaceTests.Match([.. Contact(plan.FirstContact), .. Contact(plan.SecondContact)],
            native["contact-strips"], "rigidly placed contact strips");
        await Assert.That(plan.FirstContact.Region.Outer.IsClosed(1e-12)).IsTrue();
        await Assert.That(plan.SecondContact.Region.Outer.IsClosed(1e-12)).IsTrue();
    }

    [Test]
    public async Task Should_match_native_contact_failure_for_a_hole_inside_both_strip_ends()
    {
        var native = await ReadNative();
        var obstructed = Make(Frames(Xy), new GussetSupportFaceRecord([FirstBoundary, Rectangle(4.5, 6, 5.5, 9)]));
        var a = Make(Frames(Xy), new GussetSupportFaceRecord([FirstBoundary]));
        var b = Make(Frames(Xz), new GussetSupportFaceRecord([SecondBoundary]));
        var far = Make(Frames(Xz, 100), new GussetSupportFaceRecord([SecondBoundary]));
        var hole = GussetOperations.Prepare(obstructed, b, Dimensions, GussetPlacementRecord.Center, out var refused);
        var parallel = GussetOperations.Prepare(a, a, Dimensions, GussetPlacementRecord.Center, out _);
        var disjoint = GussetOperations.Prepare(a, far, Dimensions, GussetPlacementRecord.Center, out _);
        var thin = GussetOperations.Prepare(a, b, Dimensions with { Thickness = .001 }, GussetPlacementRecord.Center, out _);
        var relief = GussetOperations.Prepare(a, b, Dimensions with { Relief = 13 }, GussetPlacementRecord.Center, out _);
        var overhang = GussetOperations.Prepare(a, b, Dimensions with { FirstLeg = 21 }, GussetPlacementRecord.Center, out _);
        var insufficient = GussetOperations.Prepare(a, b, Dimensions with { FirstLeg = 23 }, GussetPlacementRecord.Center, out _);
        await SplineSpaceTests.Match([Flag(!hole.Succeeded), Flag(!parallel.Succeeded), Flag(!disjoint.Succeeded), Flag(!thin.Succeeded),
            Flag(!relief.Succeeded), Flag(!overhang.Succeeded), Flag(!insufficient.Succeeded)], native["gusset-refusals"], "gusset qualification");
        await Assert.That(hole).IsEqualTo(new GussetResult(GussetError.UncoveredContact, 0));
        await Assert.That(refused).IsNull();
        await Assert.That(parallel.Error).IsEqualTo(GussetError.ParallelSupports);
        await Assert.That(disjoint.Error).IsEqualTo(GussetError.NoCommonSpan);
        await SplineSpaceTests.Match([Area(obstructed)], native["hole-area"], "subtracted hole area");
    }

    [Test]
    public async Task Should_match_native_directional_extents_and_bound_sampled_curves()
    {
        var native = await ReadNative();
        (PlanarProfileSegment Segment, Vector2d Direction)[] curves =
        [
            (new ProfileArc(new(1, 2), 3, .25, -3.2), new(1, 1)),
            (new ProfileConic(default, new(2, 5), new(5, 1), .55), new(0, 1)),
            (new ProfileBezier([default, new(1, 7), new(3, -6), new(6, 2)]), new(-.2, 1)),
            (new ProfileLine(new(2, 3), new(6, -2)), new(2, 1)),
        ];
        var extents = new List<double>();
        foreach (var (curve, direction) in curves)
        {
            await Assert.That(GussetGeometry3d.TryGetDirectionalExtent(curve, direction, out var a, out var b)).IsTrue();
            extents.AddRange([a, b]);
            double minimum = double.PositiveInfinity, maximum = double.NegativeInfinity;
            for (var step = 0; step <= 1024; step++)
            {
                var sample = curve.Evaluate(step / 1024d).OffsetFrom(default).Dot(direction);
                minimum = Math.Min(minimum, sample);
                maximum = Math.Max(maximum, sample);
            }
            await Assert.That(minimum).IsGreaterThanOrEqualTo(a - 1e-12);
            await Assert.That(maximum).IsLessThanOrEqualTo(b + 1e-12);
            await Assert.That(Math.Max(minimum - a, b - maximum)).IsLessThan(1e-3);
        }
        await SplineSpaceTests.Match(extents.ToArray(), native["directional-extents"], "exact directional extents");
        await SplineSpaceTests.Match([
            Flag(!GussetGeometry3d.TryGetDirectionalExtent(new ProfileConic(default, new(2, 5), new(5, 1), -.55), new(0, 1), out _, out _)),
            Flag(!GussetGeometry3d.TryGetDirectionalExtent(new ProfileBezier([default, new(1, 1e14), new(3, 4e13), new(6, -2e13)]),
                new(0, 1), out _, out _)),
        ], native["extent-refusals"], "unresolvable directional extents");
    }

    private static GussetSupportRecord Make(GussetSupportFramesRecord frames, params GussetSupportFaceRecord[] faces) =>
        GussetOperations.CreateSupport(frames, faces, out var support) == GussetError.None
            ? support! : throw new InvalidOperationException("Expected valid gusset support material.");

    private static GussetSupportFramesRecord Frames(FrameRecord plane, double x = 0) =>
        new(plane with { Origin = new(x, plane.Origin.Y, plane.Origin.Z) }, plane, Matrix(-x), Matrix(x), 1e-6);

    private static ImmutableArray<double> Matrix(double x) => [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, 0, 0, 1];

    private static PlanarProfileLoopRecord Rectangle(double x0, double y0, double x1, double y1)
    {
        Coordinate2[] points = [new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)];
        return new([.. points.Select((point, i) => new ProfileLineRecord(point, points[(i + 1) % 4]))]);
    }

    private static PlanarProfileLoopRecord Scramble(PlanarProfileLoopRecord loop)
    {
        var line = (ProfileLineRecord)loop.Segments[1];
        return new([loop.Segments[0], loop.Segments[3], loop.Segments[2], new ProfileLineRecord(line.End, line.Start)]);
    }

    private static double Area(GussetSupportRecord support) =>
        GussetGeometry3d.GetMaterialArea(support.Regions.Select(PlanarProfileConverter.ToKernel).ToArray());
    private static double[] Contact(GussetContactStrip strip) =>
        [strip.MaximumUncoveredArea, strip.Region.GetSignedArea().Value, .. Vertices(strip.Region)];
    private static double[] Vertices(PlanarProfileRegion region) =>
        region.Outer.Segments.SelectMany(piece => new[] { piece.Start.X, piece.Start.Y }).ToArray();
    private static double[] Values(Coordinate3 point) => [point.X, point.Y, point.Z];
    private static double Flag(bool value) => value ? 1 : 0;
    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("frame_gussets", "TEDTOOLKIT_FRAME_GUSSETS_REFERENCE");
}
