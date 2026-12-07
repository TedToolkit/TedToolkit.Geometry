// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the multi-section regressions in SolidCore's section_blend.rs.

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SectionBlendTests
{
    [Test]
    [Arguments("linear", 2, 0, 0, 1)]
    [Arguments("g1", 2, 1, 1, 3)]
    [Arguments("g2", 3, 2, 0, 5)]
    [Arguments("g3", 2, 3, 3, 7)]
    [Arguments("four", 4, 2, 3, 7)]
    [Arguments("five", 5, 0, 1, 7)]
    public async Task Should_interpolate_sections_and_match_pinned_boundary_and_joint_derivatives(string key,
        int sections, int start, int end, int degree)
    {
        var native = (await ReadNative())[key];
        var definition = CreateDefinition(sections, key == "linear" ? 2 : 5, start, end);
        if (key == "linear")
            definition = definition with { Sections = [[new(new(0, 0, 0)), new(new(4, 0, 1))], [new(new(0, 3, 2)), new(new(4, 5, 0))]] };
        var surface = definition.Rebuild();
        await Assert.That(surface.DegreeU).IsEqualTo(degree);
        await CompareSamples(surface, native);

        for (var i = 0; i < definition.Sections.Length; i++)
            for (var j = 0; j < definition.Sections[i].Length; j++)
            {
                var (u, v) = (i / (sections - 1d), j / (definition.Sections[i].Length - 1d));
                await Assert.That(surface.Evaluate(u, v).OffsetFrom(definition.Sections[i][j].Position).Length).IsEqualTo(0d).Within(1e-11);
                if (i == 0 || i == definition.Sections.Length - 1)
                    continue;
                var a = new Vector3d[3];
                var b = new Vector3d[3];
                var order = sections > 3 ? 3 : 2;
                surface.EvaluateDerivatives(u, v, order, 0, a, SplineKnotSide.Left);
                surface.EvaluateDerivatives(u, v, order, 0, b, SplineKnotSide.Right);
                for (var k = 0; k < order; k++)
                    await Assert.That(a[k].Subtract(b[k]).Length).IsEqualTo(0d).Within(1e-8);
            }
    }

    [Test]
    public async Task Should_keep_the_definition_on_the_portable_blend_sheet()
    {
        var native = (await ReadNative())["body"];
        var record = BrepOperations.CreateSectionBlendSheet(SurfaceConverter.ToRecord(CreateDefinition(2, 4, 1, 1)));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(rebuilt.IsOrientedSheet).IsTrue();
        await Assert.That(record.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(record.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(rebuilt.GetSurfaceArea(1e-7)).IsEqualTo(native[3]).Within(1e-6);
        await Assert.That(record.Faces[0].SurfaceLabel is SectionBlendDefinitionRecord).IsTrue();
    }

    [Test]
    public async Task Should_replay_the_motion_history_and_refuse_a_changed_control_or_missing_motion()
    {
        var native = (await ReadNative())["moved"];
        var sheet = BrepPrimitives.CreateSectionBlendSheet(CreateDefinition(4, 5, 2, 3));
        var shifted = sheet.Transform(new(new(4, -3, 1), new(2, 0, 0), new(0, .5, 0), new(0, 0, 1.5))).Translate(new(-1, 2, 3));
        var json = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(shifted));
        var record = JsonSerializer.Deserialize<BrepRecord>(json)!;
        var imported = BrepConverter.ToKernel(record, validateTopology: true);
        var face = imported.GetFace(new(0));
        var label = (SectionBlendDefinition)face.SurfaceLabel!;
        await Assert.That(label.Motions.Length).IsEqualTo(2);
        await Assert.That(label.CertifyForm(face.NurbsForm.SwapUV().ReverseU())).IsEqualTo(0d);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(imported))).IsEqualTo(json);
        await CompareSamples(face.NurbsForm, native);

        var surface = record.Faces[0].Surface!;
        var changed = surface.Controls[4] with { Y = double.BitIncrement(surface.Controls[4].Y) };
        var faceRecord = record.Faces[0];
        var tampered = record with { Faces = [faceRecord with { Surface = surface with { Controls = surface.Controls.SetItem(4, changed) } }] };
        await Assert.That(() => BrepConverter.ToKernel(tampered)).Throws<ArgumentException>();
        var original = (SectionBlendDefinitionRecord)faceRecord.SurfaceLabel!;
        var lostMotion = record with { Faces = [faceRecord with { SurfaceLabel = original with { Motions = original.Motions.RemoveAt(1) } }] };
        await Assert.That(() => BrepConverter.ToKernel(lostMotion)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_sample_polyline_stations_and_align_open_section_ends_like_the_pinned_kernel()
    {
        var native = await ReadNative();
        var stations = SectionBlendFrames.SamplePolyline([new(0, 0, 0), new(3, 0, 0), new(3, 0, 0), new(3, 4, 0)], new(0, 0, 2), 8);
        await CompareFrames(stations, native["points"], 1e-12);
        SectionBlendEnds[] ends = [new(new(0, 0, 0), new(4, 0, 0)), new(new(4, 3, 0), new(0, 3, 0)),
            new(new(0, 5, 0), new(4, 5, 0)), new(new(2, 4, 0), new(2, 6, 0))];
        var turns = SectionBlendFrames.GetOpenSectionReversals(ends);
        await Assert.That(turns.Select(t => t ? 1d : 0d).SequenceEqual(native["turns"])).IsTrue();
        await Assert.That(native["closed"][0]).IsEqualTo(1d);
        await Assert.That(() => SectionBlendFrames.GetOpenSectionReversals([new(default, default)])).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_walk_reversed_chains_and_keep_the_preceding_outward_at_an_exact_corner()
    {
        var native = await ReadNative();
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 6, 4);
        BrepEdgeId[] chain = [new(0), new(1)];
        var leave = new Vector3d(1, 2, 1);
        var toward = new Vector3d(1, 0, 0);
        await CompareFrames(sheet.GetSectionBlendFrames(chain, leave, 6, .2), native["plane-chain"], 1e-12);
        await CompareFrames(sheet.GetSectionBlendFrames([chain[1], chain[0]], leave, 6, .2), native["plane-reversed-chain"], 1e-12);

        var record = BrepConverter.ToRecordWithRadialUses(sheet);
        await CompareFrames(BrepOperations.GetSectionBlendFrames(record, chain, leave, 6, .2), native["plane-chain"], 1e-12);
        var outward = BrepOperations.GetOutwardSectionBlendFrames(record, chain, toward, 6);
        await CompareFrames(outward, native["plane-outward"], 1e-12);
        await Assert.That(outward[3].Position).IsEqualTo(new Point3d(6, 0, 0));
        await Assert.That(outward[3].Leave).IsEqualTo(new Vector3d(0, -1, 0));
        await Assert.That(outward[4].Leave).IsEqualTo(toward);
    }

    [Test]
    public async Task Should_read_curvature_and_its_arc_length_derivative_from_a_spline_support()
    {
        var native = await ReadNative();
        var surface = new BSplineSurface(2, 1, [new(0, 0, 0), new(0, 3, 0), new(1, 0, 0),
            new(1, 3, 0), new(2, 0, 1), new(2, 3, 1)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(surface, null);
        BrepEdgeId[] chain = [new(0), new(1)];
        var framed = sheet.GetSectionBlendFrames(chain, new(1, .4, .3), 6, .2);
        await CompareFrames(framed, native["spline-chain"], 2e-8);
        foreach (var frame in framed)
        {
            await Assert.That(frame.Leave.Length).IsEqualTo(1d).Within(1e-12);
            await Assert.That(frame.Curvature.Dot(frame.Leave)).IsEqualTo(0d).Within(1e-12);
            await Assert.That(frame.CurvatureChange.Dot(frame.Leave)).IsEqualTo(-frame.Curvature.LengthSquared).Within(1e-12);
        }
        var outward = sheet.GetOutwardSectionBlendFrames(chain, new(1, 0, 0), 6);
        await CompareFrames(outward, native["spline-outward"], 2e-8);
    }

    [Test]
    public async Task Should_refuse_disconnected_edges_and_an_insufficient_in_plane_leave_direction()
    {
        var native = await ReadNative();
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 6, 4);
        await Assert.That(native["normal-leave"][0]).IsEqualTo(1d);
        await Assert.That(native["near-normal-leave"][0]).IsEqualTo(1d);
        await Assert.That(native["disjoint-chain"][0]).IsEqualTo(1d);
        await Assert.That(() => sheet.GetSectionBlendFrames([new(0), new(1)], new(0, 0, 1), 6, .2)).Throws<NotSupportedException>();
        await Assert.That(() => sheet.GetSectionBlendFrames([new(0), new(1)], new(1e-14, 0, 1), 6)).Throws<NotSupportedException>();
        await Assert.That(() => sheet.GetSectionBlendFrames([new(0), new(2)], new(1, 2, 1), 6, .2)).Throws<ArgumentException>();
        await Assert.That(() => sheet.GetSectionBlendFrames([new(0)], new(1, 2, 1), 6, .95)).Throws<NotSupportedException>();
        await Assert.That(() => sheet.GetSectionBlendFrames([new(0)], new(1, 0, 0), 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sheet.GetOutwardSectionBlendFrames([new(0)], default, 6)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_select_a_shared_edge_support_by_projection_or_outward_alignment()
    {
        var native = await ReadNative();
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 6, 4, 5);
        var bottom = FindEdgeAt(new(3, 0, 0));
        var projected = box.GetSectionBlendFrames([bottom], new(1, 1, .1), 6, .2);
        var outward = box.GetOutwardSectionBlendFrames([bottom], new(0, -.2, -1), 6);
        await CompareFrames([.. projected.OrderBy(frame => frame.Position.X)], native["box-projected"], 1e-12);
        await CompareFrames([.. outward.OrderBy(frame => frame.Position.X)], native["box-outward"], 1e-12);
        await Assert.That(Math.Abs(projected[0].Leave.Y)).IsEqualTo(Math.Sqrt(.5)).Within(1e-12);
        await Assert.That(outward[0].Leave).IsEqualTo(new Vector3d(0, 0, -1));

        var upright = FindEdgeAt(new(6, 0, 2.5));
        var top = FindEdgeAt(new(6, 2, 5));
        await Assert.That(native["no-common-face"][0]).IsEqualTo(1d);
        await Assert.That(() => box.GetSectionBlendFrames([bottom, upright, top], new(1, 0, 0), 6)).Throws<NotSupportedException>();

        BrepEdgeId FindEdgeAt(Point3d midpoint)
        {
            for (var i = 0; i < box.Edges.Length; i++)
            {
                var edge = box.Edges[i];
                if (edge.Curve.Evaluate(double.Lerp(edge.Interval.Min, edge.Interval.Max, .5)) == midpoint)
                    return new(i);
            }
            throw new InvalidOperationException($"No box edge has midpoint {midpoint}.");
        }
    }

    [Test]
    [Arguments("invalid-crown")]
    [Arguments("coincident")]
    [Arguments("zero-leave")]
    public async Task Should_refuse_a_section_definition_that_cannot_hold_its_conditions(string key)
    {
        var native = (await ReadNative())[key];
        await Assert.That(native[0]).IsEqualTo(1d);
        var definition = CreateDefinition(2, 4, 1, 1);
        definition = key switch
        {
            "invalid-crown" => definition with { Start = new(SectionBlendContinuity.G1, 3.1) },
            "coincident" => definition with { Sections = definition.Sections.SetItem(1, definition.Sections[1].SetItem(1, definition.Sections[0][1])) },
            _ => definition with { Sections = definition.Sections.SetItem(0, definition.Sections[0].SetItem(1, definition.Sections[0][1] with { Leave = default })) },
        };
        if (key == "invalid-crown")
            await Assert.That(() => definition.Rebuild()).Throws<ArgumentOutOfRangeException>();
        else
            await Assert.That(() => definition.Rebuild()).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_report_missing_station_arrays_as_invalid_input()
    {
        var definition = CreateDefinition(2, 4, 1, 1);
        var incomplete = definition with { Sections = definition.Sections.SetItem(0, default) };
        await Assert.That(() => incomplete.Rebuild()).Throws<ArgumentException>();
        await Assert.That(() => SurfaceConverter.ToRecord(incomplete)).Throws<ArgumentException>();
        var record = SurfaceConverter.ToRecord(definition);
        var corrupt = record with { Sections = record.Sections.SetItem(0, default) };
        await Assert.That(() => SurfaceConverter.ToSectionBlendDefinition(corrupt)).Throws<ArgumentException>();
    }

    private static SectionBlendDefinition CreateDefinition(int sections, int stations, int first, int last) =>
        new([.. Enumerable.Range(0, sections).Select(i => Enumerable.Range(0, stations).Select(j =>
        {
            var x = (double)i;
            var y = (double)j;
            var sign = i + 1 == sections ? -1d : 1d;
            return new SectionBlendFrame(new(x + .1 * y * y, y, .01 * x * x * x + .3 * x * x - .2 * y),
                new(sign, 0, sign * .2), new(0, 0, .1), new(0, .05, 0));
        }).ToImmutableArray())], new((SectionBlendContinuity)first, .2), new((SectionBlendContinuity)last, -.1));

    private static async Task CompareSamples(BSplineSurface surface, double[] expected)
    {
        (double U, double V)[] sites = [(0, 0), (0, .5), (.23, .37), (.5, .8), (.77, .19), (1, .25), (1, 1)];
        var derivatives = new Vector3d[7];
        var index = 0;
        foreach (var (u, v) in sites)
        {
            var p = surface.EvaluateDerivatives(u, v, 3, 1, derivatives);
            Vector3d[] actual = [p.OffsetFrom(default), derivatives[1], derivatives[3], derivatives[5], derivatives[0]];
            foreach (var value in actual)
            {
                await Assert.That(value.X).IsEqualTo(expected[index++]).Within(2e-8);
                await Assert.That(value.Y).IsEqualTo(expected[index++]).Within(2e-8);
                await Assert.That(value.Z).IsEqualTo(expected[index++]).Within(2e-8);
            }
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("section_blend", "TEDTOOLKIT_SECTION_BLEND_REFERENCE");

    private static async Task CompareFrames(ImmutableArray<SectionBlendFrame> frames, double[] expected, double tolerance)
    {
        await Assert.That(frames.Length * 12).IsEqualTo(expected.Length);
        var i = 0;
        foreach (var frame in frames)
            foreach (var vector in new[] { frame.Position.OffsetFrom(default), frame.Leave, frame.Curvature, frame.CurvatureChange })
                foreach (var component in new[] { vector.X, vector.Y, vector.Z })
                    await Assert.That(component).IsEqualTo(expected[i++]).Within(tolerance);
    }
}
