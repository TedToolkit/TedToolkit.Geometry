// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/write/tests.rs::a_pcurve_is_bound_to_a_range_inside_its_own_knots.

using System.Collections.Immutable;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrPcurveClockWriterTests
{
    private const string Prefix = "toolkit:pcurve-clock";
    private const double Shift = 5e-10;
    private const double RemoteStart = 1e9;

    /// <summary>Writes a near-matched implicit pcurve on the spatial edge clock and preserves separate trim clocks.</summary>
    [Test]
    [Arguments("start")]
    [Arguments("end")]
    [Arguments("outward-start")]
    [Arguments("outward-end")]
    [Arguments("explicit")]
    [Arguments("independent")]
    [Arguments("remote-independent")]
    public async Task Should_write_a_directed_pcurve_range_on_its_authored_clock(string clock)
    {
        var box = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3));
        var index = Enumerable.Range(0, box.Edges.Length).First(i => box.Edges[i].Curve is SegmentRecord segment &&
            new Point3d(segment.End.X, segment.End.Y, segment.End.Z).OffsetFrom(new(segment.Start.X, segment.Start.Y, segment.Start.Z)).Length == 3);
        var baseline = ReadModel(CadIrGeometryWriter.WriteBody(box, Prefix));
        var input = AuthorPcurves(box, index, clock);
        input.ValidateTopology(requireMatchingTrimParameters: clock != "independent");
        var bytes = CadIrGeometryWriter.WriteBody(input, Prefix);
        var model = ReadModel(bytes);
        var spatial = clock == "remote-independent" ? new[] { RemoteStart, RemoteStart + 1 } : new[] { 0d, 3d };
        var first = clock switch
        {
            "start" => 3 * Shift,
            "outward-start" => -3 * Shift,
            _ => spatial[0],
        };
        var last = clock switch
        {
            "end" => 3 * (1 - Shift),
            "outward-end" => 3 * (1 + Shift),
            _ => spatial[1],
        };
        var midpoint = double.Lerp(spatial[0], spatial[1], .5);
        var edgeId = $"{Prefix}:edge#{index}";
        var wire = Find(model, "edges", edgeId);
        await Assert.That(Numbers(wire["carrier"]!["param_range"]!).SequenceEqual(spatial)).IsTrue();
        var uses = model["coedges"]!.AsArray().Where(use => use!["edge"]!.GetValue<string>() == edgeId).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);

        var forward = uses.Single(use => use!["sense"]!.GetValue<string>() == "forward")!;
        var reverse = uses.Single(use => use!["sense"]!.GetValue<string>() == "reversed")!;
        await Assert.That(forward["radial_next"]!.GetValue<string>()).IsEqualTo(reverse["id"]!.GetValue<string>());
        await Assert.That(reverse["radial_next"]!.GetValue<string>()).IsEqualTo(forward["id"]!.GetValue<string>());
        await AssertPcurve(forward, [first, last]);
        await AssertPcurve(reverse, [last, first]);

        var imported = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(imported.Failures.IsEmpty).IsTrue();
        var output = BrepConverter.ToKernel(imported.Regions.Single().Record, validateTopology: true);
        await Assert.That((output.Faces.Length, output.Edges.Length, output.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(output.IsManifoldSolid).IsTrue();
        await Assert.That(output.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(output.GetVolume(1e-8)).IsEqualTo(6).Within(1e-10);

        async Task AssertPcurve(JsonNode coedge, double[] expectedRange)
        {
            var link = coedge["pcurves"]!.AsArray().Single()!;
            var id = link["pcurve"]!.GetValue<string>();
            var geometry = Find(model, "pcurves", id)["geometry"]!;
            var baselineGeometry = Find(baseline, "pcurves", id)["geometry"]!;
            var directed = Numbers(link["parameter_range"]!);
            var knots = Numbers(geometry["knots"]!);
            await Assert.That(directed.SequenceEqual(expectedRange)).IsTrue();
            await Assert.That(knots[1] <= Math.Min(directed[0], directed[1]) &&
                              Math.Max(directed[0], directed[1]) <= knots[^2]).IsTrue();
            await Assert.That(geometry["poles"]!.ToJsonString()).IsEqualTo(baselineGeometry["poles"]!.ToJsonString());

            if (clock == "explicit")
            {
                // The explicitly clipped use remaps to the full edge while its support still starts earlier.
                var naturalStart = -Shift * (3 / (1 - Shift));
                await Assert.That(knots.SequenceEqual(new[] { naturalStart, naturalStart, last, last })).IsTrue();
                return;
            }

            await Assert.That(knots.SequenceEqual(new[] { first, first, last, last })).IsTrue();
            var fraction = (midpoint - knots[1]) / (knots[^2] - knots[1]);
            var expectedFraction = clock switch
            {
                "start" or "outward-end" => .49999999975000003,
                "end" or "outward-start" => .50000000025,
                _ => .5,
            };
            await Assert.That(fraction).IsEqualTo(expectedFraction).Within(1e-15);
        }
    }

    private static BrepRecord AuthorPcurves(BrepRecord box, int index, string clock)
    {
        var spatial = box.Edges[index];
        if (clock == "remote-independent")
        {
            var line = (SegmentRecord)spatial.Curve;
            spatial = spatial with
            {
                Curve = new SplineCurveRecord(1, [line.Start, line.End], Knots(RemoteStart, RemoteStart + 1), []),
                CurveLabel = null,
                Start = RemoteStart,
                End = RemoteStart + 1,
            };
        }
        var first = clock switch
        {
            "start" or "explicit" => Shift,
            "outward-start" => -Shift,
            "independent" => .2,
            "remote-independent" => RemoteStart + .25,
            _ => spatial.Start,
        };
        var last = clock switch
        {
            "end" => spatial.End - Shift,
            "outward-end" => spatial.End + Shift,
            _ => spatial.End,
        };
        return box with
        {
            Edges = box.Edges.SetItem(index, spatial),
            Loops = [.. box.Loops.Select(loop => loop with
            {
                Trims = [.. loop.Trims.Select(trim => trim.Edge == index ? AuthorPcurve(trim) : trim)],
            })],
        };

        TrimRecord AuthorPcurve(TrimRecord trim)
        {
            var controls = trim.ParameterCurve switch
            {
                SplineCurve2dRecord { Degree: 1, Controls.Length: 2 } spline => spline.Controls,
                SegmentRecord line => ImmutableArray.Create(new Coordinate2(line.Start.X, line.Start.Y),
                    new Coordinate2(line.End.X, line.End.Y)),
                _ => throw new InvalidOperationException("The box edge needs an affine UV trim."),
            };
            return trim with
            {
                ParameterCurve = new SplineCurve2dRecord(1, controls, Knots(clock == "explicit" ? spatial.Start : first, last)),
                ParameterInterval = clock == "explicit" ? new TrimIntervalRecord(first, last) : null,
            };
        }
    }

    private static ImmutableArray<double> Knots(double first, double last) => [first, first, last, last];

    private static JsonNode ReadModel(byte[] bytes) => JsonNode.Parse(bytes)!["model"]!;

    private static JsonNode Find(JsonNode model, string table, string id) =>
        model[table]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == id)!;

    private static double[] Numbers(JsonNode array) => array.AsArray().Select(node => node!.GetValue<double>()).ToArray();
}
