// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the pinned kernel corpus and the two untrusted cube cases in solidcore-convert/tests/brep.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class OpsTestCorpusTests
{
    [Test]
    public async Task Should_replay_the_record_selected_axial_round_and_measure_its_result()
    {
        var corpus = OpsTestCorpus.Open("237-fillet-concave-edge-between-two-cylinders",
            "17A89A5D9C2B28E32DF0C82D7E3C792469763AF8694336CB99FFB8C85A6E10A6",
            "70B5A7FF90C7961707AA1E6C18CDC478CBE94DB830AD03D8435E437AE672098B");
        var calls = corpus.Entry.GetProperty("calls");
        var (body, order) = corpus.Operand(calls[0].GetProperty("inputs")[0].GetString()!);
        var blend = calls[calls.GetArrayLength() - 1];
        await Assert.That(blend.GetProperty("op").GetString()).IsEqualTo("blend_dropping");
        var parameters = blend.GetProperty("params");
        var pick = parameters.GetProperty("edges").GetProperty("picked")[0];
        var selected = order.GetEdge(pick.GetProperty("index").GetInt32());
        var radius = parameters.GetProperty("sizes")[0].GetDouble();
        var source = BrepConverter.ToRecordWithRadialUses(body);
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(selected, radius)], out var result,
                out var made, out var refusal) || result is null)
            throw new InvalidOperationException($"The pinned axial round failed: {refusal}.");
        await Assert.That(refusal).IsNull();
        await Assert.That(made.Length).IsEqualTo(1);
        var rounded = BrepConverter.ToKernel(result, validateTopology: true);
        var measured = OpsTestCorpus.Rig(corpus.Entry);
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo(OpsTestCorpus.RawCounts(corpus.Entry));
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo(measured.Counts);
        await Assert.That(rounded.GetSurfaceArea(1e-8)).IsEqualTo(measured.Area).Within(1e-5);
        await Assert.That(rounded.GetVolume(1e-8)).IsEqualTo(measured.Volume).Within(1e-5);
        await Assert.That(rounded.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(rounded.CheckOutwardSolid().IsOutward).IsTrue();
    }

    [Test]
    public async Task Should_read_the_original_raw_and_healed_counts_and_refuse_a_failed_measurement()
    {
        var tangent = OpsTestCorpus.ReadEntry("018-hole-tangent-to-side-face",
            "FDEBE9E52FEDDD12918F811D06C86F1AB10229FC392E35CDE3A7582EE77D2299");
        await Assert.That(OpsTestCorpus.RawCounts(tangent)).IsEqualTo((9, 21, 12));
        await Assert.That(OpsTestCorpus.Rig(tangent).Counts).IsEqualTo((7, 17, 10));
        var failed = OpsTestCorpus.ReadEntry("4782-fillet-bar-edge-wider-than-both-faces",
            "EA7D919BEA7B9DCEFE1848F982B25C21DDE240D9DF545439011E135B9191FF43");
        await Assert.That(failed.GetProperty("rig").GetProperty("measured").GetProperty("faces").GetInt32()).IsEqualTo(5);
        var error = await Assert.That(() => OpsTestCorpus.Rig(failed)).Throws<InvalidDataException>();
        await Assert.That(error!.Message).IsEqualTo("The kernel rig did not pass this case.");
        var refused = OpsTestCorpus.ReadEntry("477-fillet-cube-corner-rounds-as-wide-as-faces-refused",
            "DA1F11A7D100474891D22EDC70B4A2EC53C2ABF2FE3686EA9218C17069F2D4D7");
        var absent = await Assert.That(() => OpsTestCorpus.Rig(refused)).Throws<InvalidDataException>();
        await Assert.That(absent!.Message).IsEqualTo("The kernel rig did not record a measurement for this case.");
    }

    [Test]
    public async Task Untrusted_cube_retains_order_until_the_healer_removes_its_short_edge()
    {
        var cube = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2));
        cube = cube with { Tolerance = 1e-6,
            Edges = [.. cube.Edges.Select(e => e with { Tolerance = 1e-6 })],
            Vertices = [.. cube.Vertices.Select(v => v with { Tolerance = 1e-6 })] };
        var (healed, order) = OpsTestCorpus.Import(cube, trusted: false);
        await Assert.That(healed.GetVolume(1e-8)).IsEqualTo(8d).Within(1e-9);
        await Assert.That((order.Faces.Length, order.Edges.Length, order.Vertices.Length)).IsEqualTo((6, 12, 8));
        for (int i = 0; i < order.Vertices.Length; i++)
        {
            var point = cube.Vertices[i].Point;
            await Assert.That(healed.GetVertex(order.GetVertex(i)).Point).IsEqualTo(new Point3d(point.X, point.Y, point.Z));
        }
        for (int i = 0; i < order.Edges.Length; i++)
        {
            var e = cube.Edges[i];
            var actual = healed.GetEdge(order.GetEdge(i));
            await Assert.That(actual.StartVertex).IsEqualTo((BrepVertexId?)order.GetVertex(e.StartVertex!.Value));
            await Assert.That(actual.EndVertex).IsEqualTo((BrepVertexId?)order.GetVertex(e.EndVertex!.Value));
        }
        for (int i = 0; i < order.Faces.Length; i++)
        {
            var f = cube.Faces[i];
            var actual = healed.GetFace(order.GetFace(i));
            await Assert.That(actual.FirstSideIsReversed).IsEqualTo(f.FirstSideIsReversed);
            var actualEdges = healed.GetLoop(actual.Loops[0]).Edges.ToArray().Select(e => (e.Edge, e.IsReversed));
            var expectedEdges = cube.Loops[f.Loops[0]].Trims.Select(t => (order.GetEdge(t.Edge!.Value), t.IsReversed));
            await Assert.That(actualEdges.SequenceEqual(expectedEdges)).IsTrue();
        }
        var split = SplitNearEndpoint(cube);
        split.ValidateTopology(requireMatchingTrimParameters: true);
        var (trusted, splitOrder) = OpsTestCorpus.Import(split, trusted: true);
        await Assert.That((splitOrder.Faces.Length, splitOrder.Edges.Length, splitOrder.Vertices.Length)).IsEqualTo((6, 13, 9));
        var tail = splitOrder.GetEdge(12);
        var shortEdge = trusted.GetEdge(tail);
        await Assert.That(shortEdge.StartVertex).IsEqualTo((BrepVertexId?)splitOrder.GetVertex(8));
        var repair = trusted.RepairDegenerateEdges();
        await Assert.That(repair.Edits.Single().Edge).IsEqualTo(tail);
        await Assert.That((repair.Body.Faces.Length, repair.Body.Edges.Length, repair.Body.Vertices.Length)).IsEqualTo((6, 12, 8));
        var changed = await Assert.That(() => OpsTestCorpus.Import(split, trusted: false)).Throws<NotSupportedException>();
        await Assert.That(changed!.Message).IsEqualTo("the healer changed the record's topology, so its record order is not known");
    }

    [Test]
    public async Task Untrusted_order_is_unavailable_for_other_solids_and_subdivided_faces()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var opened = OpsTestCorpus.Import(BrepConverter.ToRecord(box), trusted: false);
        await Assert.That(opened.Body.GetVolume()).IsEqualTo(24d).Within(1e-9);
        var plane = new PlanarSurface3d(new(1, 0, 0), new(0, 1, 0), new(0, 0, 1));
        var split = box.SplitFaces([new(0)], [(plane, new Bounds2d(-1, -1, 5, 5))]) ??
            throw new InvalidOperationException("The cutter must subdivide the bottom rectangle.");
        await Assert.That(split.Body.Faces.Length).IsEqualTo(7);
        foreach (var other in new[] { BrepPrimitives.CreatePyramid(Frame3d.Identity, 2, 2), split.Body })
        {
            var record = BrepConverter.ToRecord(other);
            var ordinary = OpsTestCorpus.Import(record, trusted: true);
            await Assert.That(ordinary.Body.IsManifoldSolid).IsTrue();
            var refused = await Assert.That(() => OpsTestCorpus.Import(record, trusted: false)).Throws<NotSupportedException>();
            await Assert.That(refused!.Message).IsEqualTo("The corpus healer can preserve record order only for an unsplit axis-aligned box.");
        }
    }

    private static BrepRecord SplitNearEndpoint(BrepRecord cube)
    {
        var edge = cube.Edges[0];
        var segment = (SegmentRecord)edge.Curve;
        const double fraction = (2 - 1e-8) / 2;
        int vertex = cube.Vertices.Length, second = cube.Edges.Length;
        var point = At(segment);
        var head = edge with { Curve = segment with { End = point }, EndVertex = vertex };
        var tail = edge with { Curve = segment with { Start = point }, StartVertex = vertex };
        return cube with { Edges = cube.Edges.SetItem(0, head).Add(tail),
            Vertices = cube.Vertices.Add(new(point, null) { Tolerance = 1e-6 }),
            Loops = [.. cube.Loops.Select(SplitLoop)] };

        static Coordinate3 At(SegmentRecord line) => new(
            line.Start.X + fraction * (line.End.X - line.Start.X), line.Start.Y + fraction * (line.End.Y - line.Start.Y),
            line.Start.Z + fraction * (line.End.Z - line.Start.Z));

        LoopRecord SplitLoop(LoopRecord loop)
        {
            var trims = ImmutableArray.CreateBuilder<TrimRecord>();
            foreach (var trim in loop.Trims)
            {
                if (trim.Edge != 0)
                {
                    trims.Add(trim);
                    continue;
                }
                var uv = (SegmentRecord)trim.ParameterCurve;
                var middle = At(uv);
                var first = trim with { ParameterCurve = uv with { End = middle } };
                var last = trim with { Edge = second, ParameterCurve = uv with { Start = middle } };
                trims.Add(trim.IsReversed ? last : first);
                trims.Add(trim.IsReversed ? first : last);
            }
            return loop with { Trims = trims.ToImmutable() };
        }
    }
}
