// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the four geom.geom_utility_p1 circle_center_3_points goldens.

using System.Security.Cryptography;
using System.Text;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarCircleFailureTests
{
    [Test]
    public async Task Should_replay_all_native_three_point_circle_statuses_and_centers()
    {
        var inputs = await Read("solidcore-geom-utility-p1-cases.json", "06EEDE5555BC394D11C0A2D9C37EA6A126DBA42B9B0C77A7335FC810499421D7");
        var answers = await Read("solidcore-geom-utility-p1-goldens.jsonl", "A9EC8468752DABC876AA0E37D7E94ECE84E210E1C09BA3C6E365C2F83028F756");
        using var fixtures = JsonDocument.Parse(inputs);
        var expected = new Dictionary<string, JsonElement>();
        foreach (var line in Encoding.UTF8.GetString(answers).Split('\n', StringSplitOptions.RemoveEmptyEntries))
        {
            using var row = JsonDocument.Parse(line);
            if (row.RootElement.TryGetProperty("case", out var label) &&
                label.GetString() is { } name && name.StartsWith("circle_center_", StringComparison.Ordinal))
                expected.Add(name, row.RootElement.Clone());
        }
        var covered = new List<string>();
        foreach (var fixture in fixtures.RootElement.GetProperty("cases").EnumerateArray())
        {
            var input = fixture.GetProperty("inputs");
            if (input.GetProperty("op").GetString() != "circle_center_3_points")
                continue;
            var name = fixture.GetProperty("name").GetString()!;
            var x = input.GetProperty("x").EnumerateArray().Select(n => n.GetDouble()).ToArray();
            var accepted = PlanarGeometry.TryGetCircleCenter(new(x[0], x[1]), new(x[2], x[3]), new(x[4], x[5]), out var point, out var cause);
            var expectedStatus = expected[name].GetProperty("ints").GetProperty("status")[0].GetInt32();
            var status = cause switch
            {
                CircleCenterFailure.CoincidentPoints => 0,
                CircleCenterFailure.CollinearPoints => 1001,
                null => 1000,
                _ => throw new InvalidOperationException($"Unexpected circle refusal: {cause}"),
            };
            await Assert.That(status).IsEqualTo(expectedStatus);
            await Assert.That(accepted).IsEqualTo(expectedStatus == 1000);
            var xy = expected[name].GetProperty("values").GetProperty("r");
            if (accepted)
            {
                await Assert.That(xy.GetArrayLength()).IsEqualTo(2);
                await Assert.That(point.DistanceTo(new(xy[0].GetDouble(), xy[1].GetDouble()))).IsLessThan(1e-12);
            }
            else
            {
                await Assert.That(xy.GetArrayLength()).IsEqualTo(0);
                await Assert.That(point).IsEqualTo(default(Point2d));
                await Assert.That(cause!.ToString()).IsEqualTo(expectedStatus == 0 ?
                    "two of the points coincide" : "the points are collinear (measure 0e0)");
            }
            covered.Add(name);
        }
        await Assert.That(covered.Order().SequenceEqual(new[] { "circle_center_coincident", "circle_center_collinear",
            "circle_center_hex", "circle_center_unit" })).IsTrue();

        static async Task<byte[]> Read(string name, string sha)
        {
            var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", name));
            await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(sha);
            return bytes;
        }
    }

    [Test]
    public async Task Should_return_the_distance_or_signed_determinant_at_the_actual_refusal_site()
    {
        await Assert.That(PlanarGeometry.TryGetCircleCenter(default, new(1, 1e-13), new(2, 0), out _, out var close)).IsFalse();
        await Assert.That(close).IsEqualTo(new CircleCenterFailure.CollinearPoints(1e-13));
        await Assert.That(close!.ToString()).IsEqualTo("the points are collinear (measure 1e-13)");
        // Three well-separated points have a finite unique circle. The native coordinate-based
        // determinant bound rejects it, and exchanging the ends changes the measure's sign.
        var a = new Point2d(2e12, 4e7);
        var b = new Point2d(2e12 + 1e7, 2e7);
        var c = new Point2d(2e12, 0);
        await Assert.That(PlanarGeometry.TryGetCircleCenter(a, b, c, out _)).IsTrue();
        await Assert.That(PlanarGeometry.TryGetCircleCenter(a, b, c, out _, out var far)).IsFalse();
        await Assert.That(far).IsEqualTo(new CircleCenterFailure.CollinearPoints(-1.6e15));
        await Assert.That(far!.ToString()).IsEqualTo("the points are collinear (measure -1.6e15)");
        await Assert.That(PlanarGeometry.TryGetCircleCenter(default, new(1e-8, 1e-10), new(2, 0), out _, out var pair)).IsFalse();
        await Assert.That(pair).IsEqualTo(new CircleCenterFailure.CoincidentPoints());
        await Assert.That(PlanarGeometry.TryGetCircleCenter(default, default, new(1e155, 0), out _, out var huge)).IsFalse();
        await Assert.That(huge).IsEqualTo(new CircleCenterFailure.CoincidentPoints());
    }
}
