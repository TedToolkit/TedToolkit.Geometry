using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("d-prism", false)]
    [Arguments("d-prism", true)]
    [Arguments("knife-edge", false)]
    [Arguments("knife-edge", true)]
    [Arguments("d-pocket", false)]
    [Arguments("d-pocket", true)]
    [Arguments("d-prism-named", false)]
    [Arguments("shallow-d-prism", false)]
    [Arguments("shallow-d-prism", true)]
    [Arguments("bored-d-prism", false)]
    [Arguments("bored-d-prism", true)]
    public async Task Should_insert_the_curved_setback_from_a_raw_solid(string name, bool moved)
    {
        var (opening, native) = await SolidCoreReference.ReadRecord("setback_curved_boundary",
            "TEDTOOLKIT_SETBACK_CURVED_BOUNDARY_REFERENCE", $"{name}-prepared");
        var tolerance = native[$"{name}-tolerance"][0];
        var (raw, corner) = await ReadRawFixture(name);
        var (vertex, selected) = ReadRawCurvedSelection(raw, corner, name);
        var movement = moved ? Transform3d.Identity.Rotate(new(2, -1, 1), .61).Translate(new(-23, 35, 8)) : Transform3d.Identity;
        var body = raw.Transform(movement);
        if (moved)
            Array.Reverse(selected);
        var stations = native[$"{name}-stations"];
        var explicitStation = name is "d-prism-named" or "shallow-d-prism" or "bored-d-prism";
        double[] requested = explicitStation ? [stations[2], stations[2], stations[2]] : [];
        await Assert.That(ExactRoundBuilder.TryPrepareSetback(body, vertex, selected, tolerance,
            out var prepared, requested, useSetbackRule: !explicitStation)).IsTrue();
        for (var i = 0; i < selected.Length; i++)
        {
            var offset = 3 * (moved ? selected.Length - 1 - i : i);
            await Assert.That(prepared!.Distances[i].Minimum).IsEqualTo(stations[offset]).Within(3e-9);
            await Assert.That(prepared.Rooms[i]).IsEqualTo(stations[offset + 1]).Within(3e-9);
            await Assert.That(prepared.Setbacks[i]).IsEqualTo(stations[offset + 2]).Within(3e-9);
        }
        await Assert.That(ExactRoundBuilder.TryBuildCurvedSetbackShell(body, vertex, selected, prepared!, tolerance,
            out var kept, out var fill, out _)).IsTrue();
        var expectedShell = BrepConverter.ToKernel(SolidCoreBrepReference.Read(opening), validateTopology: true).Transform(movement);
        await Assert.That(kept!.Vertices.Length).IsEqualTo(expectedShell.Vertices.Length);
        await Assert.That(kept.Edges.Length).IsEqualTo(expectedShell.Edges.Length);
        await Assert.That(kept.Faces.Length).IsEqualTo(expectedShell.Faces.Length);
        await Assert.That(kept.IsManifoldSolid).IsFalse();
        if (name == "d-pocket")
        {
            var oldCap = body.Faces.ToArray().Single(face => face.Loops.Length == 2);
            var newCap = kept.Faces.ToArray().Single(face => face.Loops.Length == 2);
            await Assert.That(ReferenceEquals(oldCap.Surface, newCap.Surface)).IsTrue();
            var originalOuter = body.GetLoop(oldCap.Loops[0]).Edges.ToArray();
            var retainedOuter = kept.GetLoop(newCap.Loops[0]).Edges.ToArray();
            await Assert.That(retainedOuter.Length).IsEqualTo(originalOuter.Length);
            for (var i = 0; i < originalOuter.Length; i++)
            {
                await Assert.That(retainedOuter[i].IsReversed).IsEqualTo(originalOuter[i].IsReversed);
                await Assert.That(ReferenceEquals(retainedOuter[i].ParameterCurve, originalOuter[i].ParameterCurve)).IsTrue();
            }
            await Assert.That(kept.GetLoop(newCap.Loops[1]).Edges.Length).IsEqualTo(body.GetLoop(oldCap.Loops[1]).Edges.Length + 1);
        }
        var matched = new HashSet<int>();
        foreach (var edge in kept.Edges.ToArray())
        {
            var start = kept.GetVertex(edge.StartVertex!.Value).Point;
            var end = kept.GetVertex(edge.EndVertex!.Value).Point;
            var id = Enumerable.Range(0, expectedShell.Edges.Length).Single(i =>
                IsEdge(expectedShell.GetEdge(new(i)), start, end) || IsEdge(expectedShell.GetEdge(new(i)), end, start));
            await Assert.That(matched.Add(id)).IsTrue();
            foreach (var t in new[] { .2, .5, .8 })
            {
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(t));
                await Assert.That(expectedShell.ClosestPointOnEdge(new(id), point, tolerance / 8)?.Distance ?? double.PositiveInfinity)
                    .IsLessThan(tolerance).Because($"retained native edge {id} at {t:R}");
            }
        }

        await Assert.That(fill!.TryClosePreparedShell(kept, out var solid)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(body, vertex, selected.AsSpan(0, 2), out var refused, tolerance)).IsFalse();
        await Assert.That(refused).IsNull();
        var expected = native[$"{name}-closed"];
        await Assert.That(solid!.IsManifoldSolid).IsTrue();
        await Assert.That(solid.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(solid.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(solid.Faces.Length).IsEqualTo((int)expected[2]);
        await CheckSeamLifts(solid, kept.Faces.Length, tolerance);

        var record = BrepConverter.ToRecordWithRadialUses(solid);
        var serialized = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        serialized.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(serialized, validateTopology: true).IsManifoldSolid).IsTrue();
        var measures = BrepOperations.Measure(serialized, 1e-7);
        await Assert.That(measures.SurfaceArea).IsEqualTo(expected[3]).Within(2e-4);
        await Assert.That(measures.Volume).IsEqualTo(expected[4]).Within(2e-4);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(serialized, new BrepTessellationOptions(.045)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        // Subtract one for each inner loop when counting face contributions.
        var holes = expectedShell.Faces.ToArray().Sum(face => face.Loops.Length - 1);
        await Assert.That(mesh.Euler).IsEqualTo((int)(expected[0] - expected[1] + expected[2]) - holes);
        if (name == "d-pocket")
        {
            var air = solid.ClassifyPoint(movement.Transform(new Point3d(20, 20, 17)), includeBoundary: false);
            var material = solid.ClassifyPoint(movement.Transform(new Point3d(20, 20, 7)), includeBoundary: false);
            await Assert.That(air.Location).IsEqualTo(BrepPointLocation.Region);
            await Assert.That(solid.GetRegion(air.Region!.Value).IsExterior).IsTrue();
            await Assert.That(material.Location).IsEqualTo(BrepPointLocation.Region);
            await Assert.That(solid.GetRegion(material.Region!.Value).IsVoid).IsFalse();
        }
        if (name == "shallow-d-prism")
        {
            var limit = native["shallow-d-prism-rail-limit"];
            await Assert.That(requested[0]).IsEqualTo(limit[1]).Within(1e-12);
            await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(body, vertex, selected, limit[0], out var exceeded, tolerance)).IsFalse();
            await Assert.That(exceeded).IsNull();
        }

        bool IsEdge(BrepEdge edge, Point3d a, Point3d b) =>
            expectedShell.GetVertex(edge.StartVertex!.Value).Point.OffsetFrom(a).Length < tolerance &&
            expectedShell.GetVertex(edge.EndVertex!.Value).Point.OffsetFrom(b).Length < tolerance;
    }

    [Test]
    public async Task Should_insert_the_curved_setback_short_of_the_shallow_miter()
    {
        const string name = "shallow-d-prism";
        var (raw, corner) = CreateRawCurvedFixture(name);
        var (vertex, selected) = ReadRawCurvedSelection(raw, corner, name);
        // The straight top rail x = 7 meets the circular rail of radius 8 at y = -sqrt(15).
        var miterDistance = 6 + Math.Sqrt(15);
        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(raw, vertex, selected, miterDistance,
            out var collapsed, out var limit)).IsFalse();
        await Assert.That(collapsed).IsNull();
        await Assert.That(limit!.Value.Kind).IsEqualTo(CurvedSetbackLimitKind.PastRails);
        await Assert.That(limit.Value.Edge).IsEqualTo(selected[0].Edge);
        await Assert.That(limit.Value.Distance).IsEqualTo(miterDistance - 2e-8).Within(1e-9);
        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(raw, vertex, selected, .25,
            out var tooShort, out var crossing)).IsFalse();
        await Assert.That(tooShort).IsNull();
        await Assert.That(crossing!.Value.Kind).IsEqualTo(CurvedSetbackLimitKind.RailsCross);
        await Assert.That(crossing.Value.Edge).IsEqualTo(selected[0].Edge);
        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(raw, vertex, selected, 9.85, out var retained)).IsTrue();
        await Assert.That(retained!.IsManifoldSolid).IsTrue();
    }

    [Test]
    [Arguments("d-prism")]
    [Arguments("knife-edge")]
    [Arguments("d-pocket")]
    public async Task Should_insert_the_curved_setback_at_the_default_tolerance(string name)
    {
        var (raw, corner) = await ReadRawFixture(name);
        var (vertex, selected) = ReadRawCurvedSelection(raw, corner, name);
        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(raw, vertex, selected, out var solid)).IsTrue();
        await Assert.That(solid!.IsManifoldSolid).IsTrue();
        await Assert.That(solid.GetMaterialCensus()).IsEqualTo((1, 0));
    }

    private static async Task<(Brep Body, Point3d Corner)> ReadRawFixture(string name)
    {
        if (name is not ("d-pocket" or "bored-d-prism"))
            return CreateRawCurvedFixture(name);
        var (input, _) = await SolidCoreReference.ReadRecord("setback_curved_boundary",
            "TEDTOOLKIT_SETBACK_CURVED_BOUNDARY_REFERENCE", $"{name}-raw");
        var corner = name == "d-pocket" ? new Point3d(24, 20 + Math.Sqrt(48), 10) : new(8, 6, 20);
        return (BrepConverter.ToKernel(SolidCoreBrepReference.Read(input), validateTopology: true), corner);
    }
}
