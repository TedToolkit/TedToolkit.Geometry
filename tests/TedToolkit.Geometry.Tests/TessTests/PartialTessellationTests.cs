using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PartialTessellationTests
{
    /// <summary>Checks which source faces and wire edges remain indexed when one part of the body is refused.</summary>
    [Test]
    [Arguments("box")]
    [Arguments("shifted-trim")]
    [Arguments("bad-shared-edge")]
    [Arguments("bad-wire")]
    [Arguments("bad-wire-projective")]
    [Arguments("bad-box")]
    public async Task Should_match_the_native_extent_of_a_mesh_refusal(string scenario)
    {
        var native = (await SolidCoreReference.ReadObservations("partial_tessellation",
            "TEDTOOLKIT_PARTIAL_TESSELLATION_REFERENCE"))[scenario];
        var baseline = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4));
        var source = baseline;
        var targetEdge = Enumerable.Range(0, source.Edges.Length).Single(i =>
        {
            var edge = source.Edges[i];
            var points = new[] { source.Vertices[edge.StartVertex!.Value].Point, source.Vertices[edge.EndVertex!.Value].Point };
            return points.Contains(default) && points.Contains(new Coordinate3(10, 0, 0));
        });
        var expectedFaces = Array.Empty<int>();
        int? expectedEdge = null;
        var badWire = -1;
        switch (scenario)
        {
            case "shifted-trim":
                var face = Enumerable.Range(0, source.Faces.Length).Single(index =>
                    source.Faces[index].Loops.SelectMany(loop => source.Loops[loop].Trims)
                        .Select(trim => source.Edges[trim.Edge!.Value])
                        .All(edge => source.Vertices[edge.StartVertex!.Value].Point.X == 0 && source.Vertices[edge.EndVertex!.Value].Point.X == 0));
                expectedFaces = [face];
                expectedEdge = source.Loops[source.Faces[face].Loops[0]].Trims[0].Edge;
                source = ShiftTrim(source, face);
                break;
            case "bad-shared-edge":
                expectedEdge = targetEdge;
                expectedFaces = source.Edges[targetEdge].Uses!.Value.Select(use => use.Face).Order().ToArray();
                source = source with { Edges = source.Edges.SetItem(targetEdge, ReverseInterval(source.Edges[targetEdge])) };
                break;
            case "bad-wire":
            case "bad-wire-projective":
                var wire = source.Edges[targetEdge] with { Uses = [] };
                var refusedWire = scenario == "bad-wire" ? ReverseInterval(wire) : WireWithZeroWeight(source, wire);
                var firstWire = source.Edges.Length;
                var exterior = Enumerable.Range(0, source.Regions.Length).Single(i => source.Regions[i].IsExterior);
                badWire = firstWire + 1;
                source = source with
                {
                    Edges = [.. source.Edges, wire, refusedWire],
                    Shells = [.. source.Shells, new ShellRecord([], [firstWire, badWire])],
                    Regions = source.Regions.SetItem(exterior, source.Regions[exterior] with
                    {
                        Shells = [.. source.Regions[exterior].Shells, new(source.Shells.Length, false)],
                    }),
                };
                break;
            case "bad-box":
                for (var index = 0; index < source.Faces.Length; index++)
                    source = ShiftTrim(source, index);
                break;
        }

        var settings = new BrepTessellationOptions(.01) { IncludeCornerNormals = true, MaximumPlanningDegreeOfParallelism = 3 };
        if (native[0] == 0)
        {
            await Assert.That(() => BrepTessellator.TessellateAvailable(source, settings)).Throws<NotSupportedException>();
            return;
        }

        var mesh = BrepTessellator.TessellateAvailable(source, settings);
        var serial = BrepTessellator.TessellateAvailable(source, new BrepTessellationOptions(.01) { IncludeCornerNormals = true });
        await Assert.That(mesh.UnmeshedFaces.SequenceEqual(serial.UnmeshedFaces)).IsTrue();
        await Assert.That(mesh.UnsampledEdges.SequenceEqual(serial.UnsampledEdges)).IsTrue();
        await Assert.That(mesh.Triangles.SequenceEqual(serial.Triangles)).IsTrue();
        var quality = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo((int)native[1]);
        await Assert.That(mesh.UnmeshedFaces.Length).IsEqualTo((int)native[2]);
        await Assert.That(mesh.UnsampledEdges.Length).IsEqualTo((int)native[3]);
        await Assert.That(mesh.EdgeVertices.Count(samples => !samples.IsEmpty)).IsEqualTo((int)native[4]);
        await Assert.That(mesh.EdgeVertices.Count(samples => samples.IsEmpty)).IsEqualTo((int)native[5]);
        await Assert.That(quality.Area).IsEqualTo(native[6]).Within(1e-12);
        await Assert.That(quality.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        await Assert.That(mesh.UnmeshedFaces.Select(report => report.Face).SequenceEqual(expectedFaces)).IsTrue();
        foreach (var report in mesh.UnmeshedFaces)
        {
            await Assert.That(report.Edge).IsEqualTo(expectedEdge);
            await Assert.That(report.Reason.Length).IsGreaterThan(0);
        }
        if (scenario == "bad-shared-edge")
        {
            await Assert.That(mesh.EdgeVertices[targetEdge].IsEmpty).IsTrue();
            foreach (var face in expectedFaces)
                await Assert.That(mesh.GetFaceEdges(face).Contains(targetEdge)).IsTrue();
        }
        if (badWire >= 0)
        {
            await Assert.That(mesh.UnsampledEdges.Single().Edge).IsEqualTo(badWire);
            await Assert.That(mesh.UnsampledEdges[0].Reason.Length).IsGreaterThan(0);
            await Assert.That(mesh.EdgeVertices[badWire - 1].Length).IsGreaterThanOrEqualTo(2);
            await Assert.That(mesh.EdgeVertices[badWire].IsEmpty).IsTrue();
            await Assert.That(quality.OpenEdges).IsEqualTo(0);
        }
        if (scenario is "bad-wire" or "bad-shared-edge")
            await Assert.That(() => BrepTessellator.TessellateAll(source, settings)).Throws<ArgumentException>();
        if (scenario == "bad-wire-projective")
            await Assert.That(() => BrepTessellator.TessellateAll(source, settings)).Throws<ArithmeticException>();
    }

    /// <summary>Checks that a face lacking its authored chart does not consume the rest of the body.</summary>
    [Test]
    public async Task Should_retain_the_cylinder_caps_when_the_wall_chart_is_absent()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 5));
        var options = new BrepTessellationOptions(.02) { UseFaceSizing = true };
        var complete = BrepTessellator.TessellateAvailable(source, options);
        await Assert.That(complete.UnmeshedFaces.IsEmpty).IsTrue();
        var wall = Enumerable.Range(0, source.Faces.Length).Single(i => source.Faces[i].SurfaceLabel is CylinderSurfaceRecord);
        var missing = source with { Faces = source.Faces.SetItem(wall, source.Faces[wall] with { Surface = null }) };
        var partial = BrepTessellator.TessellateAvailable(missing, options);
        var report = partial.UnmeshedFaces.Single();
        await Assert.That(report.Face).IsEqualTo(wall);
        await Assert.That(report.Edge).IsNull();
        await Assert.That(partial.CountFacesWithTriangles()).IsEqualTo(2);
        await Assert.That(partial.EdgeVertices.All(samples => !samples.IsEmpty)).IsTrue();
    }

    /// <summary>Checks that a failed face fill cannot leave stale triangles or normal slots in the next attempt.</summary>
    [Test]
    public async Task Should_rebuild_from_shared_edges_when_a_face_boundary_cannot_close()
    {
        var original = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4));
        var face = original.Faces.Length - 1;
        var loopId = original.Faces[face].Loops[0];
        var loop = original.Loops[loopId];
        var first = loop.Trims[0];
        var changed = original with
        {
            Loops = original.Loops.SetItem(loopId, loop with
            {
                Trims = loop.Trims.SetItem(0, first with { IsReversed = !first.IsReversed }),
            }),
        };
        var options = new BrepTessellationOptions(.01) { IncludeCornerNormals = true };
        var baseline = BrepTessellator.TessellateAvailable(original, options);
        var mesh = BrepTessellator.TessellateAvailable(changed, options);
        await Assert.That(mesh.UnmeshedFaces.Single().Face).IsEqualTo(face);
        await Assert.That(mesh.UnmeshedFaces[0].Edge).IsNull();
        await Assert.That(mesh.Triangles.SequenceEqual(baseline.Triangles.Where(t => t.Face != face))).IsTrue();
        await Assert.That(mesh.CornerNormals.SequenceEqual(baseline.CornerNormals.Take(mesh.Triangles.Length))).IsTrue();
        await Assert.That(mesh.Vertices.SequenceEqual(baseline.Vertices)).IsTrue();
        await Assert.That(mesh.EdgeVertices.Zip(baseline.EdgeVertices, (a, b) => a.SequenceEqual(b)).All(same => same)).IsTrue();
    }

    /// <summary>Keeps available mesh refusals and samples when an earlier fill restarts before a later trim check is published.</summary>
    [Test]
    public async Task Should_preserve_available_face_boundary_refusals_across_a_parallel_restart()
    {
        var original = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4));
        const int fillFace = 0;
        var trimFace = original.Faces.Length - 1;
        var fillLoopId = original.Faces[fillFace].Loops[0];
        var fillLoop = original.Loops[fillLoopId];
        var first = fillLoop.Trims[0];
        var shifted = ShiftTrim(original, trimFace);
        var changed = shifted with
        {
            Loops = shifted.Loops.SetItem(fillLoopId, fillLoop with
            {
                Trims = fillLoop.Trims.SetItem(0, first with { IsReversed = !first.IsReversed }),
            }),
        };
        var serial = new BrepTessellationOptions(.01) { IncludeCornerNormals = true };
        var parallel = new BrepTessellationOptions(.01) { IncludeCornerNormals = true, MaximumPlanningDegreeOfParallelism = 4 };
        var expected = BrepTessellator.TessellateAvailable(changed, serial);

        await Assert.That(expected.UnmeshedFaces.Select(report => report.Face).SequenceEqual([fillFace, trimFace])).IsTrue();
        await Assert.That(expected.UnmeshedFaces[0].Edge).IsNull();
        await Assert.That(expected.UnmeshedFaces[1].Edge).IsEqualTo(original.Loops[original.Faces[trimFace].Loops[0]].Trims[0].Edge);
        await Assert.That(expected.CountFacesWithTriangles()).IsEqualTo(original.Faces.Length - 2);

        var preparedSerial = BrepTessellator.PrepareAvailable(changed, serial).Evaluate();
        var preparedParallel = BrepTessellator.PrepareAvailable(changed, parallel).Evaluate();
        foreach (var mesh in new[] { BrepTessellator.TessellateAvailable(changed, parallel), preparedSerial, preparedParallel })
        {
            await Assert.That(mesh.UnmeshedFaces.SequenceEqual(expected.UnmeshedFaces)).IsTrue();
            await Assert.That(mesh.UnsampledEdges.SequenceEqual(expected.UnsampledEdges)).IsTrue();
            await Assert.That(mesh.Vertices.SequenceEqual(expected.Vertices)).IsTrue();
            await Assert.That(mesh.Triangles.SequenceEqual(expected.Triangles)).IsTrue();
            await Assert.That(mesh.CornerNormals.SequenceEqual(expected.CornerNormals)).IsTrue();
            await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(expected.EdgeVertices.Length);
            await Assert.That(mesh.EdgeVertices.Zip(expected.EdgeVertices, (a, b) => a.SequenceEqual(b)).All(same => same)).IsTrue();
        }
    }

    [Test]
    public async Task Should_count_each_stored_triangle_face_label_once()
    {
        var mesh = new BrepMesh([new(0, 0, 0), new(1, 0, 0), new(0, 1, 0)],
            [new(0, 1, 2, 2), new(2, 1, 0, 2), new(0, 1, 99, 1), new(0, 1, 2, int.MaxValue),
                new(0, 1, 2, -1), new(-1, 1, 2, -1)], []);

        await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(4);
        await Assert.That(mesh.GetFacesWithTriangles(4).SequenceEqual([false, false, true, false])).IsTrue();
    }

    [Test]
    public async Task Should_count_zero_faces_for_empty_and_default_triangle_buffers()
    {
        var wire = new BrepMesh([new(0, 0, 0), new(1, 0, 0)], [], [[0, 1]]);
        var defaultMesh = new BrepMesh(default, default, default);

        await Assert.That(wire.CountFacesWithTriangles()).IsEqualTo(0);
        await Assert.That(defaultMesh.CountFacesWithTriangles()).IsEqualTo(0);
    }

    private static EdgeRecord ReverseInterval(EdgeRecord edge) => edge with { Start = edge.End, End = edge.Start };

    private static EdgeRecord WireWithZeroWeight(BrepRecord record, EdgeRecord edge)
    {
        var start = record.Vertices[edge.StartVertex!.Value].Point;
        var end = record.Vertices[edge.EndVertex!.Value].Point;
        return edge with
        {
            Curve = new HomogeneousSplineCurveRecord(1, [new(start, 1), new(new(-end.X, -end.Y, -end.Z), -1)], [0, 0, 1, 1]),
            CurveLabel = null, Start = 0, End = 1,
        };
    }

    private static BrepRecord ShiftTrim(BrepRecord record, int face)
    {
        var index = record.Faces[face].Loops[0];
        var loop = record.Loops[index];
        var trim = loop.Trims[0];
        var line = (SegmentRecord)trim.ParameterCurve;
        var shifted = new SegmentRecord(line.Start with { X = line.Start.X + 1 }, line.End with { X = line.End.X + 1 });
        return record with { Loops = record.Loops.SetItem(index, loop with { Trims = loop.Trims.SetItem(0, trim with { ParameterCurve = shifted }) }) };
    }
}
