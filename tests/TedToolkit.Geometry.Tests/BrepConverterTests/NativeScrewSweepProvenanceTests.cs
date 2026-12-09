// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the independent station and half-angle checks in solidcore/src/surface/procedural_sweep.rs::checked.

using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeScrewSweepProvenanceTests
{
    private const double Pitch = 1.5;

    /// <summary>Preserves an exact native exchange label whose station width cannot rebuild a managed screw form.</summary>
    [Test]
    [Arguments("small-claim", false)]
    [Arguments("wide", true)]
    [Arguments("rounded-map", true)]
    [Arguments("clamped-profile", true)]
    [Arguments("point-law", true)]
    [Arguments("exterior-profile", false)]
    public async Task Should_retain_only_an_admitted_native_wide_span_label(string scenario, bool agrees)
    {
        const double numerator = 13.799999999999965;
        const double weight = 2.3;
        var profile = new BSplineCurve(1, [new(5, 0, 0), new(numerator / weight, 0, .5)], [0, 0, 1, 1], [1.25, weight]);
        var law = new RadialSweepLaw(new(1, 0, 0), [(0, 0), (Math.Tau, -.5)]);
        var definition = new ScrewSweepSurface3d(profile, default, new(0, 0, 1), Pitch, new(0, Math.Tau), law);
        var stations = Enumerable.Range(0, 9).Select(i => i * (Math.Tau / 8)).ToArray();
        if (!definition.TryRebuildNurbsForm(stations, out var form))
            throw new InvalidOperationException("The exact fixture cache did not rebuild.");

        var net = form.NurbsForm.SwapUV();
        var payload = Payload(net, profile, [0, Math.Tau], [Math.Tau / 16], scenario == "small-claim" ? .0005 : 20);
        var authored = payload["solid"]!["faces"]![0]!["surface"]!["definition"]!;
        authored["profile"]!["homogeneous"]![1]![0] = numerator;
        authored["map"]!["a"]![0] = JsonNode.Parse("-0.0");
        switch (scenario)
        {
            case "rounded-map":
                var scale = Math.ScaleB(1, -60);
                await Assert.That(.5 + scale).IsEqualTo(.5);
                authored["map"]!["a"]![0] = .5;
                authored["map"]!["b"]![0] = scale;
                break;
            case "clamped-profile":
                authored["map"]!["a"]![0] = -.25;
                authored["map"]!["b"]![0] = 1.5;
                break;
            case "point-law":
                await Assert.That(() => new RadialSweepLaw(new(1, 0, 0), [(0, 0), (double.Epsilon, 1)]))
                    .Throws<ArgumentException>();
                var rawLaw = authored["motion"]!["law"]!;
                rawLaw["angles"] = Pair(0, double.Epsilon);
                rawLaw["offsets"] = Pair(0, 1);
                break;
            case "exterior-profile":
                authored["profile"]!["knots"] = Numbers([-.25, 0, 1, 1.25]);
                break;
        }
        await Assert.That(definition.TryRebuildNurbsForm([0, Math.Tau], [Math.Tau / 16], out _)).IsFalse();

        var turn = Math.PI - Math.Tau / 16;
        var nativeCorner = definition.Evaluate(turn, 0);
        var cachedCorner = net.Evaluate(0, 0);
        var cornerGap = double.Hypot(double.Hypot(nativeCorner.X - cachedCorner.X, nativeCorner.Y - cachedCorner.Y),
            nativeCorner.Z - cachedCorner.Z);
        await Assert.That(cornerGap).IsGreaterThan(.0005);
        await Assert.That(cornerGap).IsLessThan(13);

        using var document = JsonDocument.Parse(payload.ToJsonString());
        var source = SolidCoreNativeBrepFile.Decode(SolidCoreNativeBrepFile.FromPayload(document.RootElement).Encode());
        var sourceLabel = source.Solid.GetProperty("faces")[0].GetProperty("surface");
        var sourceControl = sourceLabel.GetProperty("definition").GetProperty("profile").GetProperty("homogeneous")[1];
        var sourceNumerator = sourceControl[0].GetDouble();
        var sourceWeight = sourceControl[3].GetDouble();
        await Assert.That((sourceNumerator / sourceWeight) * sourceWeight).IsNotEqualTo(sourceNumerator);
        var record = BrepConverter.FromSolidCoreNative(source);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((1, 4, 4));
        await Assert.That(record.Faces[0].ScrewSweep is null).IsTrue();
        await Assert.That(record.Faces[0].NativeScrewSweepProvenance is not null).IsEqualTo(agrees);

        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        var face = body.GetFace(new(0));
        await Assert.That(face.ScrewSweepDefinition is null).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(36.921331776415386).Within(1e-6);
        await Assert.That(face.Surface.Evaluate(.37, 1.1).Z).IsEqualTo(net.Evaluate(.37, 1.1).Z).Within(1e-12);

        var exported = BrepConverter.ToRecordWithRadialUses(body);
        exported.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(exported.Faces[0].NativeScrewSweepProvenance is not null).IsEqualTo(agrees);
        if (exported.Faces[0].NativeScrewSweepProvenance is not { } provenance)
            return;

        await Assert.That(SolidCoreTaggedBinary.Encode(provenance.Surface).SequenceEqual(SolidCoreTaggedBinary.Encode(sourceLabel)))
            .IsTrue();
        var nativePayload = JsonNode.Parse(source.Payload.GetRawText())!;
        nativePayload["solid"]!["faces"]![0]!["surface"] = JsonNode.Parse(provenance.Surface.GetRawText());
        using var nativeDocument = JsonDocument.Parse(nativePayload.ToJsonString());
        var roundTripped = SolidCoreNativeBrepFile.Decode(SolidCoreNativeBrepFile.FromPayload(nativeDocument.RootElement).Encode());
        await Assert.That(roundTripped.Encode().SequenceEqual(source.Encode())).IsTrue();

        var raw = roundTripped.Solid.GetProperty("faces")[0].GetProperty("surface").GetProperty("definition");
        var restoredNumerator = raw.GetProperty("profile").GetProperty("homogeneous")[1][0].GetDouble();
        var restoredShift = raw.GetProperty("map").GetProperty("a")[0].GetDouble();
        await Assert.That(BitConverter.DoubleToInt64Bits(restoredNumerator)).IsEqualTo(BitConverter.DoubleToInt64Bits(numerator));
        var sourceShift = sourceLabel.GetProperty("definition").GetProperty("map").GetProperty("a")[0].GetDouble();
        await Assert.That(BitConverter.DoubleToInt64Bits(restoredShift)).IsEqualTo(BitConverter.DoubleToInt64Bits(sourceShift));
        if (scenario is "wide" or "point-law")
            await Assert.That(BitConverter.DoubleToInt64Bits(restoredShift)).IsEqualTo(long.MinValue);

        var moved = BrepConverter.ToRecordWithRadialUses(body.Transform(Transform3d.Identity.Translate(new(0, 0, 2))));
        await Assert.That(moved.Faces[0].NativeScrewSweepProvenance is null).IsTrue();
        var stale = moved with { Faces = [moved.Faces[0] with { NativeScrewSweepProvenance = provenance }] };
        var reread = BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(stale, validateTopology: true));
        await Assert.That(reread.Faces[0].NativeScrewSweepProvenance is null).IsTrue();
    }

    /// <summary>Preserves existing operational imports when the native spline has exterior knots.</summary>
    [Test]
    public async Task Should_keep_the_existing_operational_screw_on_an_exterior_profile()
    {
        var profile = BSplineCurve.CreateUnclamped(1, [new(5, 0, 0), new(6, 0, .5)], [-.25, 0, 1, 1.25]);
        var law = new RadialSweepLaw(new(1, 0, 0), [(0, 0), (Math.Tau, -.5)]);
        var definition = new ScrewSweepSurface3d(profile, default, new(0, 0, 1), Pitch, new(0, Math.Tau), law);
        var stations = Enumerable.Range(0, 9).Select(i => i * (Math.Tau / 8)).ToArray();
        var halves = Enumerable.Repeat(Math.Tau / 16, 8).ToArray();
        if (!definition.TryRebuildNurbsForm(stations, halves, out var form))
            throw new InvalidOperationException("The operational fixture cache did not rebuild.");

        var net = form.NurbsForm.SwapUV();
        await Assert.That(net.KnotsU[0]).IsEqualTo(-.25);
        await Assert.That(net.KnotsU[^1]).IsEqualTo(1.25);
        var payload = Payload(net, profile, stations, halves, form.FormDeviationBound);
        using var document = JsonDocument.Parse(payload.ToJsonString());
        var record = BrepConverter.FromSolidCoreNative(SolidCoreNativeBrepFile.FromPayload(document.RootElement));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Faces[0].ScrewSweep is not null).IsTrue();
        await Assert.That(record.Faces[0].NativeScrewSweepProvenance is null).IsTrue();
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.GetFace(new(0)).ScrewSweepDefinition is not null).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    private static JsonObject Payload(BSplineSurface sheet, BSplineCurve profile, double[] stations, double[] halves, double bound)
    {
        var (u0, u1) = sheet.DomainU;
        var (v0, v1) = sheet.DomainV;
        var points = new[] { sheet.Evaluate(u0, v0), sheet.Evaluate(u1, v0), sheet.Evaluate(u1, v1), sheet.Evaluate(u0, v1) };
        var edges = new JsonArray();
        var trims = new JsonArray();
        Add(0, 0, 1, true, sheet.CreateIsoCurveAtV(v0), new(u0, v0), new(u1, v0));
        Add(1, 1, 2, true, sheet.CreateIsoCurveAtU(u1), new(u1, v0), new(u1, v1));
        Add(2, 3, 2, false, sheet.CreateIsoCurveAtV(v1), new(u0, v1), new(u1, v1));
        Add(3, 0, 3, false, sheet.CreateIsoCurveAtU(u0), new(u0, v0), new(u0, v1));

        var face = new JsonObject
        {
            ["surface"] = Sweep(),
            ["nurbs"] = Surface(sheet),
            ["domain"] = new JsonArray(Pair(u0, u1), Pair(v0, v1)),
            ["loops"] = new JsonArray(new JsonObject { ["kind"] = "edges", ["edges"] = trims }),
        };

        var faces = new JsonArray(new JsonObject { ["face"] = 0, ["forward"] = true });
        var shell = new JsonObject { ["kind"] = "faces", ["faces"] = faces, ["wires"] = new JsonArray() };
        var region = new JsonObject { ["shells"] = new JsonArray(0), ["void"] = false };
        return new JsonObject
        {
            ["solid"] = new JsonObject
            {
                ["version"] = 5, ["tolerance"] = 2e-5,
                ["faces"] = new JsonArray(face), ["edges"] = edges,
                ["vertices"] = new JsonArray(points.Select(p => (JsonNode?)new JsonObject
                    { ["point"] = Point(p), ["tolerance"] = 2e-5 }).ToArray()),
                ["shells"] = new JsonArray(shell), ["regions"] = new JsonArray(region),
            },
            ["metadata"] = new JsonObject { ["version"] = 1, ["preserve_boundaries"] = false },
            ["runtime"] = new JsonObject { ["size"] = 0 },
        };

        void Add(int edge, int start, int end, bool forward, BSplineCurve source, Point2d a, Point2d b)
        {
            var first = source.DomainStart;
            var last = source.DomainEnd;
            var pcurve = new JsonObject
            {
                ["kind"] = "spline", ["knots"] = Numbers([first, first, last, last]),
                ["points"] = new JsonArray(Pair(a.X, a.Y), Pair(b.X, b.Y)),
            };
            var use = new JsonObject { ["face"] = 0, ["loop"] = 0, ["position"] = edge, ["upper"] = !forward };
            edges.Add(new JsonObject { ["curve"] = Curve(source), ["interval"] = Pair(first, last),
                ["vertices"] = new JsonArray(start, end), ["tolerance"] = 2e-5, ["uses"] = new JsonArray(use) });
            trims.Add(new JsonObject { ["edge"] = edge, ["forward"] = forward, ["pcurve"] = pcurve });
        }

        JsonObject Sweep() => new()
        {
            ["kind"] = "sweep",
            ["definition"] = new JsonObject
            {
                ["profile"] = Curve(profile),
                ["motion"] = new JsonObject { ["kind"] = "screw", ["origin"] = Numbers([0, 0, 0]),
                    ["axis"] = Numbers([0, 0, 1]), ["pitch"] = Pitch,
                    ["law"] = new JsonObject { ["direction"] = Numbers([1, 0, 0]), ["angles"] = Pair(0, Math.Tau),
                        ["offsets"] = Pair(0, -.5) } },
                ["stations"] = Numbers(stations), ["half_angles"] = Numbers(halves),
                ["map"] = new JsonObject { ["a"] = Pair(0, 0), ["b"] = Pair(1, 1), ["swapped"] = false },
                ["bound"] = bound,
            },
        };
    }

    private static JsonObject Surface(BSplineSurface surface)
    {
        var rational = !surface.Weights.IsEmpty;
        var rows = new JsonArray();
        for (var u = 0; u < surface.ControlPointCountU; u++)
        {
            var row = new JsonArray();
            for (var v = 0; v < surface.ControlPointCountV; v++)
            {
                var i = u * surface.ControlPointCountV + v;
                var p = surface.ControlPoints[i];
                row.Add(rational ? Homogeneous(p, surface.Weights[i]) : Point(p));
            }
            rows.Add(row);
        }
        return new() { ["kind"] = rational ? "rational_spline" : "spline",
            ["u_knots"] = Numbers(surface.KnotsU), ["v_knots"] = Numbers(surface.KnotsV),
            [rational ? "homogeneous" : "points"] = rows };
    }

    private static JsonObject Curve(BSplineCurve curve)
    {
        var rational = !curve.Weights.IsEmpty;
        var poles = new JsonArray();
        for (var i = 0; i < curve.ControlPoints.Length; i++)
            poles.Add(rational ? Homogeneous(curve.ControlPoints[i], curve.Weights[i]) : Point(curve.ControlPoints[i]));
        return new() { ["kind"] = rational ? "rational_spline" : "spline", ["knots"] = Numbers(curve.Knots),
            [rational ? "homogeneous" : "points"] = poles };
    }

    private static JsonArray Point(Point3d p) => Numbers([p.X, p.Y, p.Z]);
    private static JsonArray Homogeneous(Point3d p, double w) => Numbers([p.X * w, p.Y * w, p.Z * w, w]);
    private static JsonArray Pair(double a, double b) => Numbers([a, b]);

    private static JsonArray Numbers(ReadOnlySpan<double> values)
    {
        var array = new JsonArray();
        foreach (var value in values)
            array.Add(value);
        return array;
    }
}
