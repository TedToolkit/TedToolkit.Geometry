// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts walls_stop_at_the_first_body_in_their_way in solidcore-ops/src/stop.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class StopAtBodiesTests
{
    private static readonly Vector3d Up = new(0, 0, 1);

    /// <summary>Keeps the part below the slab and ignores the length of the supplied sweep direction.</summary>
    [Test]
    [Arguments(1d)]
    [Arguments(2d)]
    [Arguments(1e-12)]
    public async Task Should_stop_a_wall_at_the_underside_of_a_slab(double scale)
    {
        var wall = Wall();
        var slab = Box(new(-1, -1, 20), 12, 2, 2);
        var result = Required(BrepOperations.StopAtBodies(Record(wall), [Record(slab)], [default], Up.Scale(scale)));
        await CheckWall(result, 200, 20);
        await Assert.That(result.FaceSources.All(face => face.Index == 0)).IsTrue();
        await Assert.That(wall.GetFaceArea(new(0))).IsEqualTo(500d).Within(1e-9);
        await Assert.That(slab.Faces.Length).IsEqualTo(6);
        await Assert.That(slab.GetVolume()).IsEqualTo(48d).Within(1e-9);
    }

    /// <summary>Keeps the lower lid as the first obstruction with either input order.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_stop_at_the_nearer_sheet_in_either_tool_order(bool nearerFirst)
    {
        var slab = Record(Box(new(-1, -1, 20), 12, 2, 2));
        var lid = Record(Lid(8));
        BrepRecord[] tools = nearerFirst ? [lid, slab] : [slab, lid];
        var result = Required(BrepOperations.StopAtBodies(Record(Wall()), tools, [default], Up));
        await CheckWall(result, 80, 8);
        await Assert.That(result.FaceSources.All(face => face.Index == 0)).IsTrue();
    }

    /// <summary>Preserves the original face ID for each leg of a joined open wall after both imprints.</summary>
    [Test]
    public async Task Should_preserve_both_wall_face_sources_through_record_exchange()
    {
        var elbow = new Point3d(10, 0, 0);
        var wall = BrepPrimitives.CreateExtrusion([new LineSegment3d(default, elbow),
            new LineSegment3d(elbow, new(10, 6, 0))], Up, 50, capEnds: false);
        var slab = Record(Box(new(-1, -1, 20), 12, 8, 2));
        var lid = Record(Lid(8, depth: 8));
        var result = Required(BrepOperations.StopAtBodies(Record(wall), [slab, lid], [default], Up));
        var output = await CheckWall(result, 128, 8);
        await Assert.That(result.FaceSources.Select(face => face.Index).ToArray()).IsEquivalentTo(new[] { 0, 1 });
        for (var i = 0; i < output.Faces.Length; i++)
        {
            var expected = wall.GetFaceArea(result.FaceSources[i]) * (8d / 50);
            await Assert.That(output.GetFaceArea(new(i))).IsEqualTo(expected).Within(1e-8);
        }
    }

    /// <summary>Returns no cut when the supplied box is outside the wall's swept area.</summary>
    [Test]
    public async Task Should_return_null_when_a_tool_is_out_of_the_way()
    {
        var aside = Record(Box(new(40, 40, 0), 10, 10, 10));
        await Assert.That(BrepOperations.StopAtBodies(Record(Wall()), [aside], [default], Up)).IsNull();
    }

    /// <summary>Refuses a wall that would run beside a half-width block and continue above it.</summary>
    [Test]
    public async Task Should_refuse_a_wall_that_runs_beyond_a_partial_obstruction()
    {
        var half = Record(Box(new(-1, -1, 20), 6, 2, 2));
        var high = Record(Lid(30));
        var walls = Record(Wall());
        await Assert.That(() => BrepOperations.StopAtBodies(walls, [half, high], [default], Up)).Throws<NotSupportedException>();
    }

    /// <summary>Rejects missing starts, nonfinite coordinates, invalid direction lengths, and cancellation.</summary>
    [Test]
    public async Task Should_validate_start_data_and_cancellation_at_the_portable_entry()
    {
        var wall = Record(Wall());
        var tool = Record(Lid(8));
        await Assert.That(() => BrepOperations.StopAtBodies(wall, [tool], [], Up)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.StopAtBodies(wall, [tool], [new(double.NaN, 0, 0)], Up)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.StopAtBodies(wall, [tool], [default], default)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.StopAtBodies(wall, [tool], [default], Up.Scale(Math.BitDecrement(1e-12))))
            .Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.StopAtBodies(wall, [tool], [default], new(0, 0, double.MaxValue)))
            .Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.StopAtBodies(wall, [tool], [default], Up, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static Brep Wall() => BrepPrimitives.CreateExtrusion([new LineSegment3d(default, new(10, 0, 0))],
        Up, 50, capEnds: false);

    private static Brep Lid(double height, double depth = 2) =>
        BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(-1, -1, height)), 12, depth);

    private static Brep Box(Point3d origin, double length, double width, double height) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin.OffsetFrom(default)), length, width, height);

    private static BrepRecord Record(Brep body) => BrepConverter.ToRecordWithRadialUses(body);

    private static BrepStopAtBodiesRecordResult Required(BrepStopAtBodiesRecordResult? result) =>
        result ?? throw new InvalidOperationException("The source fixture must divide the wall.");

    private static async Task<Brep> CheckWall(BrepStopAtBodiesRecordResult result, double area, double top)
    {
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var walls = BrepConverter.ToKernel(result.Body, validateTopology: true);
        await Assert.That(walls.IsManifoldSolid).IsFalse();
        await Assert.That(walls.CheckTopology()).IsEmpty();
        await Assert.That(result.FaceSources.Length).IsEqualTo(walls.Faces.Length);
        var total = Enumerable.Range(0, walls.Faces.Length).Sum(i => walls.GetFaceArea(new(i)));
        await Assert.That(total).IsEqualTo(area).Within(1e-8);
        var bounds = walls.GetBounds(BrepBoundsMode.Tight, modelTolerance: 0);
        await Assert.That(bounds.Min.Z).IsEqualTo(0d).Within(1e-9);
        await Assert.That(bounds.Max.Z).IsEqualTo(top).Within(1e-8);
        return walls;
    }
}
