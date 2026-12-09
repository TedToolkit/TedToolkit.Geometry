// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RingCutFloorShellTests
{
    /// <summary>Verifies that the native ring-cut frame keeps its thin floor and sealed core beside the opened outer wall.</summary>
    [Test]
    public async Task Should_open_the_outer_ring_wall_and_keep_a_sealed_core()
    {
        var input = await ReadNativeFrame();
        var fingerprint = JsonSerializer.Serialize(input);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var opening = RingWallAt(stock, 97.5);
        var output = BrepOperations.Shell(input, -.5, [opening]);
        output.ValidateTopology(requireMatchingTrimParameters: true);
        var wall = BrepConverter.ToKernel(output, validateTopology: true);
        await Assert.That(wall.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(wall.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(wall.IsManifoldSolid).IsTrue();
        await Assert.That(wall.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That((wall.Faces.Length, wall.Edges.Length, wall.Vertices.Length)).IsEqualTo((42, 100, 66));
        await Assert.That(Enumerable.Range(0, wall.Edges.Length).All(edge => wall.GetRadialEdgeUses(new(edge)).Length == 2)).IsTrue();
        await Assert.That(wall.GetVolume(1e-9)).IsEqualTo(21044).Within(1e-7);
        await Assert.That(wall.GetSurfaceArea(1e-9)).IsEqualTo(83978.5).Within(1e-7);

        Point3d core = new(50, 50, 8);
        Point3d vent = new(99.25, 50, 8);
        Point3d floor = new(10, 10, 17.75);
        await Assert.That(new[] { RoomAt(stock, core), RoomAt(stock, vent), RoomAt(stock, floor) })
            .IsEquivalentTo([Room.Material, Room.Material, Room.Material]);
        await Assert.That(RoomAt(wall, core)).IsEqualTo(Room.BoundedVoid);
        await Assert.That(RoomAt(wall, vent)).IsEqualTo(Room.Exterior);
        await Assert.That(RoomAt(wall, floor)).IsEqualTo(Room.Material);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(fingerprint);
    }

    /// <summary>Verifies refusal when the native frame uses another gauge or the opposite ring wall.</summary>
    [Test]
    [Arguments(97.5, -.25)]
    [Arguments(2.5, -.5)]
    public async Task Should_refuse_an_unsupported_gauge_or_ring_wall(double openingX, double thickness)
    {
        var input = await ReadNativeFrame();
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var opening = RingWallAt(stock, openingX);

        await Assert.That(() => BrepOperations.Shell(input, thickness, [opening])).Throws<NotSupportedException>();
    }

    /// <summary>Verifies that an otherwise valid preserved outer wall carrying a local face zone is not regenerated.</summary>
    [Test]
    public async Task Should_refuse_when_a_retained_outer_wall_has_its_own_tolerance()
    {
        var input = await ReadNativeFrame();
        var original = BrepConverter.ToKernel(input, validateTopology: true);
        var opening = RingWallAt(original, 97.5);
        var retained = RingWallAt(original, 0).Index;
        var custom = input with
        {
            Faces = input.Faces.SetItem(retained, input.Faces[retained] with { Tolerance = 2 * original.Tolerance }),
        };
        custom.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(custom, validateTopology: true);
        await Assert.That(stock.GetFace(new(retained)).Tolerance).IsEqualTo(2 * original.Tolerance);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(() => BrepOperations.Shell(custom, -.5, [opening])).Throws<NotSupportedException>();
    }

    /// <summary>Verifies the native thin-floor and exact two-wall floor cases through the ordinary Boolean-built stock.</summary>
    [Test]
    [Arguments(2.5, 1250.0, 638.75)]
    [Arguments(2.0, 1360.0, 669.0)]
    public async Task Should_shell_the_reduced_native_frame_after_boolean_construction(double ringTop, double stockVolume, double wallVolume)
    {
        var block = Box(0, 0, 0, 20, 20, 5);
        var recess = Box(5, 5, 3, 15, 15, 6);
        var ring = Difference(Box(2, 2, -1, 18, 18, ringTop), Box(7, 7, -2, 13, 13, 3));
        var source = Difference(Difference(block, recess), ring);
        var record = BrepConverter.ToRecordWithRadialUses(source);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var stock = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.GetVolume(1e-9)).IsEqualTo(stockVolume).Within(1e-8);
        var opening = Enumerable.Range(0, stock.Faces.Length).Select(index => new BrepFaceId(index)).Single(face =>
            stock.GetFace(face).Plane is { } plane && plane.Origin.X == 18 && plane.AxisU.X == 0 && plane.AxisV.X == 0);

        var portable = BrepOperations.Shell(record, -.5, [opening]);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var wall = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(wall.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(wall.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(wall.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That((wall.Faces.Length, wall.Edges.Length, wall.Vertices.Length)).IsEqualTo((42, 100, 66));
        await Assert.That(wall.GetVolume(1e-9)).IsEqualTo(wallVolume).Within(1e-8);
        await Assert.That(RoomAt(wall, new(10, 10, 1))).IsEqualTo(Room.BoundedVoid);
        await Assert.That(RoomAt(wall, new(18.25, 10, 1))).IsEqualTo(Room.Exterior);
        await Assert.That(RoomAt(wall, new(6, 6, (3 + ringTop) / 2))).IsEqualTo(Room.Material);

        await VerifyUnmovedEdges(record, portable, ringTop);
        await Assert.That(portable.Edges.Any(edge => record.Edges.Any(old => old.Curve == edge.Curve &&
            old.Start <= edge.Start && edge.End <= old.End && (old.Start < edge.Start || edge.End < old.End)))).IsTrue();

        static Brep Box(double x0, double y0, double z0, double x1, double y1, double z1)
        {
            if (!Frame3d.TryCreate(new(x0, y0, z0), new(1, 0, 0), new(0, 1, 0), out var frame))
                throw new InvalidOperationException("Could not construct the native Cartesian frame.");
            return BrepPrimitives.CreateBox(frame, x1 - x0, y1 - y0, z1 - z0);
        }

        static Brep Difference(Brep stock, Brep tool) => Brep.Boolean(stock, tool, BrepBooleanOperation.Difference);
    }

    private static async Task VerifyUnmovedEdges(BrepRecord source, BrepRecord result, double ringTop)
    {
        var retained = 0;
        var retainedOwners = 0;
        var replacedPortalOwners = 0;
        var reversedRays = 0;
        var boundedSplines = 0;
        foreach (var old in source.Edges)
        {
            var first = source.Vertices[old.StartVertex!.Value].Point;
            var last = source.Vertices[old.EndVertex!.Value].Point;
            var matches = result.Edges.Where(edge =>
            {
                var start = result.Vertices[edge.StartVertex!.Value].Point;
                var end = result.Vertices[edge.EndVertex!.Value].Point;
                return Near(first, start) && Near(last, end) || Near(first, end) && Near(last, start);
            }).ToArray();
            if (matches.Length == 0)
                continue;
            await Assert.That(matches.Length).IsEqualTo(1);
            var held = matches[0];
            retained++;
            if (old.IsRayTraversalReversed)
                reversedRays++;
            await Assert.That(held.Curve).IsEqualTo(old.Curve);
            await Assert.That((held.Start, held.End, held.IsRayTraversalReversed))
                .IsEqualTo((old.Start, old.End, old.IsRayTraversalReversed));

            var originalUses = old.Uses.GetValueOrDefault();
            var retainedUses = held.Uses.GetValueOrDefault();
            await Assert.That((originalUses.Length, retainedUses.Length)).IsEqualTo((2, 2));
            foreach (var use in originalUses)
            {
                var chart = source.Faces[use.Face].Plane;
                await Assert.That(chart is not null).IsTrue();
                // At the roof of the opened ring, the spatial rim survives but its portal wall
                // is replaced by the oppositely oriented bridge to the upper offset boundary.
                if (IsPortalRoofEdge(first, last) && AtPortal(chart))
                {
                    await Assert.That(ExteriorNormalX(source, use.Face)).IsEqualTo(-1);
                    var replacement = retainedUses.Where(owner => AtPortal(result.Faces[owner.Face].Plane) &&
                        ExteriorNormalX(result, owner.Face) == 1).ToArray();
                    await Assert.That(replacement.Length).IsEqualTo(1);
                    replacedPortalOwners++;
                    continue;
                }

                var matchingOwners = retainedUses.Where(owner => result.Faces[owner.Face].Plane == chart).ToArray();
                await Assert.That(matchingOwners.Length).IsEqualTo(1);
                retainedOwners++;
                var expected = TrimAt(source, use);
                var actual = TrimAt(result, matchingOwners[0]);
                if (expected.ParameterInterval is not null && expected.ParameterCurve is SplineCurve2dRecord)
                    boundedSplines++;
                await Assert.That(actual.ParameterInterval).IsEqualTo(expected.ParameterInterval);
                await Assert.That(actual.IsReversed).IsEqualTo(expected.IsReversed);
                await Assert.That(JsonSerializer.Serialize(actual.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(expected.ParameterCurve));
            }
        }

        await Assert.That(retained).IsEqualTo(46);
        await Assert.That((retainedOwners, replacedPortalOwners)).IsEqualTo((91, 1));
        await Assert.That(reversedRays > 0 && boundedSplines > 0).IsTrue();

        static TrimRecord TrimAt(BrepRecord body, EdgeUseReferenceRecord use) =>
            body.Loops[body.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];

        bool IsPortalRoofEdge(Coordinate3 first, Coordinate3 last)
        {
            var a = new Coordinate3(18, 2, ringTop);
            var b = new Coordinate3(18, 18, ringTop);
            return Near(first, a) && Near(last, b) || Near(first, b) && Near(last, a);
        }

        static bool AtPortal(PlanarSurfaceRecord? chart) => chart is PlaneSurfaceRecord plane &&
            plane.Origin.X == 18 && plane.AxisU.X == 0 && plane.AxisV.X == 0;

        static double ExteriorNormalX(BrepRecord body, int face)
        {
            var shellUse = body.Regions.Single(region => region.IsExterior).Shells.SelectMany(shell =>
                body.Shells[shell.Shell].Faces.Where(use => use.Face == face).Select(use => use.IsReversed ^ shell.IsReversed)).Single();
            var plane = (PlaneSurfaceRecord)body.Faces[face].Plane!;
            return (shellUse ? -1 : 1) * (plane.AxisU.Y * plane.AxisV.Z - plane.AxisU.Z * plane.AxisV.Y);
        }

        static bool Near(Coordinate3 first, Coordinate3 last) => Math.Abs(first.X - last.X) <= 1e-12 &&
            Math.Abs(first.Y - last.Y) <= 1e-12 && Math.Abs(first.Z - last.Z) <= 1e-12;
    }

    private static BrepFaceId RingWallAt(Brep stock, double x) => Enumerable.Range(0, stock.Faces.Length)
        .Select(index => new BrepFaceId(index)).Single(face =>
        {
            var edges = stock.GetFaceEdgeIds(face);
            return edges.Length == 4 && edges.All(id =>
            {
                var edge = stock.GetEdge(id);
                return edge.StartVertex is { } start && edge.EndVertex is { } end &&
                    stock.GetVertex(start).Point.X == x && stock.GetVertex(end).Point.X == x;
            });
        });

    private static Room RoomAt(Brep body, Point3d point)
    {
        if (body.ClassifyPoint(point).Region is not { } id)
            return Room.Unresolved;
        var region = body.GetRegion(id);
        return region.IsExterior ? Room.Exterior : region.IsVoid ? Room.BoundedVoid : Room.Material;
    }

    private static async Task<BrepRecord> ReadNativeFrame()
    {
        const string name = "545-shell-ring-cut-frame-open-at-an-outer-wall.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("E0FB339714E14644DF94AA67132B70942F56D1D9D8C9C3DE0EED84489B0E76BC");
        using var data = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(data);
        var source = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b22"));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }

    private enum Room
    {
        Unresolved,
        Exterior,
        BoundedVoid,
        Material,
    }
}
