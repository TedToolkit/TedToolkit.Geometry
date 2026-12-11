// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Security.Cryptography;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class EiffelTowerSectionTests
{
    [Test]
    public async Task Should_replay_the_pinned_linear_rails_and_native_control_nets()
    {
        var inputs = ReadAsset("solidcore-custom-fillet-input.json", "4D50C7FEC6A035D7503FFF261FDF7586B0E24413CD72934FE499646674B68CA1");
        var goldens = ReadAsset("solidcore-custom-fillet-goldens.jsonl", "DCC5F8388BA87C75B02C1EB546C0A46453D6D0724E61324007130B06C62470DB");
        using var cases = JsonDocument.Parse(File.ReadAllBytes(inputs));
        var rows = new Dictionary<string, JsonElement>();
        foreach (var line in File.ReadLines(goldens))
        {
            using var row = JsonDocument.Parse(line);
            if (row.RootElement.TryGetProperty("case", out var name))
                rows.Add(name.GetString()!, row.RootElement.GetProperty("values").Clone());
        }
        var count = 0;
        foreach (var entry in cases.RootElement.GetProperty("cases").EnumerateArray())
        {
            var input = entry.GetProperty("inputs");
            if (input.GetProperty("op").GetString() != "create")
                continue;
            var a = input.GetProperty("rail1");
            var b = input.GetProperty("rail2");
            if (a.GetProperty("cpts").GetArrayLength() != 2 || b.GetProperty("cpts").GetArrayLength() != 2)
                continue;
            var name = entry.GetProperty("name").GetString()!;
            var expected = rows[name];
            var points = input.GetProperty("points").EnumerateArray().Select(p => (Point(p[0]), Point(p[1]))).ToArray();
            var ok = ExactRoundBuilder.TryCreateEiffelTowerRuledSurface(Rail(a), Rail(b), points,
                input.GetProperty("tol").GetDouble(), out var surface);
            await Assert.That(ok).IsEqualTo(expected.GetProperty("status")[0].GetDouble() == 0).Because(name);
            count++;
            if (surface is null)
            {
                await Assert.That(ok).IsFalse().Because(name);
                continue;
            }
            var dims = expected.GetProperty("new_dims");
            await Assert.That((surface.ControlPointCountU - 1, surface.ControlPointCountV - 1, surface.DegreeU, surface.DegreeV))
                .IsEqualTo(((int)dims[0].GetDouble(), (int)dims[1].GetDouble(), (int)dims[2].GetDouble(), (int)dims[3].GetDouble())).Because(name);
            await CheckKnots(surface.KnotsU.ToArray(), expected.GetProperty("new_u"), name);
            await CheckKnots(surface.KnotsV.ToArray(), expected.GetProperty("new_v"), name);
            await CheckPoles(surface, expected.GetProperty("new_cpts"), name);
        }
        await Assert.That(count).IsEqualTo(23);
    }

    [Test]
    public async Task Should_build_the_two_tangent_arcs_and_the_strict_point_section()
    {
        var h = Math.Sqrt(3) / 2;
        var c = new Point3d(0, 0, 2);
        var d = new Point3d(0, h, 1.5);
        var end = new Point3d(0, h + 1, 1.5);
        await Assert.That(ExactRoundBuilder.TryCreateEiffelTowerSection(default, end, c, d, 1e-6, out var section)).IsTrue();
        var knot = section!.Knots[section.Degree + 1];
        var join = section.Evaluate(knot);
        await Assert.That(join.OffsetFrom(c).Length).IsEqualTo(2d).Within(1e-12);
        await Assert.That(join.OffsetFrom(d).Length).IsEqualTo(1d).Within(1e-12);
        foreach (var f in new[] { .17, .46, .78 })
        {
            await Assert.That(section.Evaluate(double.Lerp(section.DomainStart, knot, f)).OffsetFrom(c).Length).IsEqualTo(2d).Within(1e-12);
            await Assert.That(section.Evaluate(double.Lerp(knot, section.DomainEnd, f)).OffsetFrom(d).Length).IsEqualTo(1d).Within(1e-12);
        }
        await Assert.That(section.Evaluate(section.DomainEnd).OffsetFrom(end).Length).IsLessThan(1e-12);
        await Assert.That(ExactRoundBuilder.TryCreateEiffelTowerSection(default, new(0, 0, .25), c, d, .3, out var point)).IsTrue();
        await Assert.That(point!.Evaluate(.5)).IsEqualTo(c);
    }

    [Test]
    public async Task Should_sample_the_second_rail_at_the_first_rails_knots()
    {
        var first = new LineSegment3d(default, new(1, 0, 0)).ToBSplineCurve();
        var second = new LineSegment3d(new(-1, 0, 0), new(2, 0, 0)).ToBSplineCurve()
            .Reparameterize(new(-1, 2));
        var left = new Point3d(0, 1, 0);
        var right = new Point3d(1, 1, 0);
        await Assert.That(ExactRoundBuilder.TryCreateEiffelTowerRuledSurface(first, second,
            [(left, left), (right, right)], .001, out var surface)).IsTrue();
        await Assert.That(surface!.DomainU).IsEqualTo((0d, 1d));
        await Assert.That(surface.Evaluate(0, .7)).IsEqualTo(left);
        await Assert.That(surface.Evaluate(.5, .3).OffsetFrom(new(.5, 1, 0)).Length).IsLessThan(1e-12);
        await Assert.That(surface.Evaluate(1, 1)).IsEqualTo(right);
    }

    private static string ReadAsset(string file, string digest)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", file);
        if (System.Convert.ToHexString(SHA256.HashData(File.ReadAllBytes(path))) != digest)
            throw new InvalidDataException($"Changed SolidCore fixture {file}.");
        return path;
    }

    private static Point3d Point(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble());

    private static BSplineCurve Rail(JsonElement rail) => new(rail.GetProperty("p").GetInt32(),
        rail.GetProperty("cpts").EnumerateArray().Select(Point).ToArray(),
        rail.GetProperty("u").EnumerateArray().Select(t => t.GetDouble()).ToArray());

    private static async Task CheckKnots(double[] knots, JsonElement expected, string name)
    {
        await Assert.That(knots.Length).IsEqualTo(expected.GetArrayLength()).Because(name);
        for (var i = 0; i < knots.Length; i++)
            await Assert.That(knots[i]).IsEqualTo(expected[i].GetDouble()).Within(1e-12).Because(name);
    }

    private static async Task CheckPoles(BSplineSurface surface, JsonElement expected, string name)
    {
        var net = new List<double>();
        for (var i = 0; i < surface.ControlPoints.Length; i++)
        {
            var point = surface.ControlPoints[i];
            var weight = surface.Weights.IsEmpty ? 1 : surface.Weights[i];
            net.AddRange([point.X * weight, point.Y * weight, point.Z * weight, surface.Weights.IsEmpty ? -double.MaxValue : weight]);
        }
        if (expected.ValueKind == JsonValueKind.Array)
        {
            await Assert.That(net.SequenceEqual(expected.EnumerateArray().Select(x => x.GetDouble()))).IsTrue().Because(name);
            return;
        }
        await Assert.That(net.Count).IsEqualTo(expected.GetProperty("n").GetInt32()).Because(name);
        var sums = new[] { net.Sum(), net.Sum(x => Math.Abs(x)), net.Select((x, i) => (i + 1) * x).Sum() };
        var block = expected.GetProperty("blocks").EnumerateArray().Single();
        for (var i = 0; i < sums.Length; i++)
            await Assert.That(sums[i]).IsEqualTo(block[i].GetDouble()).Within(1e-9 * Math.Max(1, Math.Abs(block[i].GetDouble()))).Because(name);
    }
}
