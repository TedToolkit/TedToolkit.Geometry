// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the saved native sector operand in SolidCore kernel gallery case #844.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeAnnularSectorWriterTests
{
    [Test]
    public async Task Should_retain_the_archived_half_turn_and_unlabelled_outer_rim_clock()
    {
        var raw = ReadSavedSector();
        var source = BrepConverter.FromSolidCoreRecord(raw);
        var file = await CheckRoundTrip(source, Frame3d.Identity, 56, 44, 60, Math.PI);
        var rebuilt = BrepConverter.FromSolidCoreNative(file);
        var edges = raw.GetProperty("edges");
        var written = file.Solid.GetProperty("edges");

        foreach (var field in new[] { "regions", "shells", "vertices" })
            await Assert.That(JsonElement.DeepEquals(raw.GetProperty(field), file.Solid.GetProperty(field))).IsTrue().Because(field);
        foreach (var (original, modern) in raw.GetProperty("faces").EnumerateArray().Zip(file.Solid.GetProperty("faces").EnumerateArray()))
        {
            foreach (var field in new[] { "surface", "domain", "loops" })
                await Assert.That(JsonElement.DeepEquals(original.GetProperty(field), modern.GetProperty(field))).IsTrue().Because(field);
            if (original.TryGetProperty("nurbs", out var form))
                foreach (var axis in new[] { "u_knots", "v_knots" })
                    await Assert.That(JsonElement.DeepEquals(form.GetProperty(axis), modern.GetProperty("nurbs").GetProperty(axis)))
                        .IsTrue().Because(axis);
        }
        foreach (var (original, modern) in edges.EnumerateArray().Zip(written.EnumerateArray()))
            foreach (var field in new[] { "interval", "vertices", "uses", "curve" })
                await Assert.That(JsonElement.DeepEquals(original.GetProperty(field), modern.GetProperty(field))).IsTrue().Because(field);

        var circles = Enumerable.Range(0, rebuilt.Edges.Length).Where(index => rebuilt.Edges[index].CurveLabel is CircleRecord).ToArray();
        await Assert.That(circles.SequenceEqual(new[] { 4, 6, 11 })).IsTrue();
        var rim = rebuilt.Edges[10];
        await Assert.That(rim.CurveLabel).IsNull();
        await Assert.That((rim.Start, rim.End)).IsEqualTo((0d, 1d));
        await Assert.That(rim.Curve is HomogeneousSplineCurveRecord { Degree: 2, Controls.Length: 5 }).IsTrue();
        var rational = (HomogeneousSplineCurveRecord)rim.Curve;
        await Assert.That(rational.Knots.SequenceEqual(new[] { 0d, 0d, 0d, .5, .5, 1d, 1d, 1d })).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_write_the_two_radial_closures_of_a_quarter_sector(bool downward)
    {
        var frame = Frame3d.Identity;
        if (downward && !Frame3d.TryCreate(new(2, -3, 5), new(1, 0, 0), new(0, -1, 0), out frame))
            throw new InvalidOperationException("Invalid cardinal frame.");
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylindricalBox(frame, 4, 1.5, 3.5, 0, 90));
        await Assert.That(source.Faces.Count(face => face is { Plane: null, Surface: { DegreeU: 1, DegreeV: 1 } }))
            .IsEqualTo(2);
        var file = await CheckRoundTrip(source, frame, 3.5, 1.5, 4, Math.PI / 2);
        await Assert.That(file.Solid.GetProperty("faces").EnumerateArray().Count(face =>
            face.GetProperty("surface").GetProperty("kind").GetString() == "plane")).IsEqualTo(4);
    }

    private static async Task<SolidCoreNativeBrepFile> CheckRoundTrip(BrepRecord source, Frame3d frame,
        double outer, double inner, double height, double sweep)
    {
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var bytes = BrepConverter.ToSolidCoreNative(source, preserveBoundaries: true).Encode();
        var file = SolidCoreNativeBrepFile.Decode(bytes);
        var restored = BrepConverter.FromSolidCoreNative(file);
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(file.Solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(file.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsTrue();
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(restored, preserveBoundaries: true).Encode())).IsTrue();
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        var expectedCrossSection = sweep * (outer * outer - inner * inner) / 2;
        var expectedVolume = expectedCrossSection * height;
        var expectedArea = sweep * height * (outer + inner) + 2 * expectedCrossSection + 2 * height * (outer - inner);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That((body.Regions.Length, body.Shells.Length)).IsEqualTo((2, 2));
        var shellSides = body.Shells.ToArray().Select(shell => shell.Faces.ToArray()).ToArray();
        await Assert.That(shellSides[0].Length).IsEqualTo(6);
        await Assert.That(shellSides[1].Length).IsEqualTo(6);
        await Assert.That(shellSides[0].All(side => shellSides[1].Count(other =>
            other.Face == side.Face && other.IsReversed != side.IsReversed) == 1)).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(expectedVolume).Within(2e-8 * expectedVolume);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(expectedArea).Within(2e-8 * expectedArea);
        await Assert.That(Region(inner / 2, sweep / 2)).IsEqualTo(new BrepRegionId(0));
        await Assert.That(Region((outer + inner) / 2, sweep / 2)).IsEqualTo(new BrepRegionId(1));
        await Assert.That(Region((outer + inner) / 2, sweep + Math.PI / 4)).IsEqualTo(new BrepRegionId(0));

        var (uses, samples, gap) = MeasureHeldTrims(body);
        await Assert.That((uses, samples)).IsEqualTo((24, 408));
        await Assert.That(gap).IsLessThanOrEqualTo(1e-9);
        return file;

        BrepRegionId? Region(double radius, double angle) => body.ClassifyPoint(
            frame.ToWorld(new Point3d(radius * Math.Cos(angle), radius * Math.Sin(angle), height / 2)),
            includeBoundary: false).Region;
    }

    private static (int Uses, int Samples, double MaximumGap) MeasureHeldTrims(Brep body)
    {
        var useCount = 0;
        var sampleCount = 0;
        var maximum = 0d;
        for (var index = 0; index < body.Edges.Length; index++)
        {
            var id = new BrepEdgeId(index);
            var edge = body.GetEdge(id);
            var uses = body.GetRadialEdgeUses(id);
            if (uses is not [var first, var second] || first.Face == second.Face || first.IsUpper == second.IsUpper)
                return (useCount, sampleCount, double.PositiveInfinity);
            foreach (var use in uses)
            {
                useCount++;
                var face = body.GetFace(use.Face);
                var trim = body.GetLoopTrim(new(use.Face, false), face.Loops[use.LoopIndex], use.TrimIndex);
                for (var station = 0; station <= 16; station++)
                {
                    var fraction = station / 16d;
                    var uv = body.EvaluateParameterTrim(trim with { IsReversed = false }, fraction);
                    var point = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                    Point3d lift;
                    var debit = 0d;
                    if (face.Plane is { } plane)
                        lift = plane.Evaluate(uv.X, uv.Y);
                    else
                    {
                        var form = face.Surface;
                        var u = Math.Clamp(uv.X, form.DomainU.Start, form.DomainU.End);
                        var v = Math.Clamp(uv.Y, form.DomainV.Start, form.DomainV.End);
                        var drift = Math.Abs(u - uv.X) + Math.Abs(v - uv.Y);
                        if (drift != 0 && !HasRoundoffBoundary(form, face, drift))
                            return (useCount, sampleCount, double.PositiveInfinity);
                        debit = Math.BitIncrement(2048 * drift);
                        lift = form.Evaluate(u, v);
                    }
                    maximum = Math.Max(maximum, double.Hypot(double.Hypot(lift.X - point.X, lift.Y - point.Y), lift.Z - point.Z) + debit);
                    sampleCount++;
                }
            }
        }
        return (useCount, sampleCount, maximum);
    }

    private static bool HasRoundoffBoundary(BSplineSurface form, BrepFace face, double drift)
    {
        if (!(drift <= 1e-12) || face.SurfaceLabel is not CylinderFaceLabel || form.DegreeU + form.DegreeV != 3 ||
            !HasClampedBezierCells(form.KnotsU, form.DegreeU) || !HasClampedBezierCells(form.KnotsV, form.DegreeV))
            return false;
        foreach (var weight in form.Weights)
            if (!(weight is >= .5 and <= 1))
                return false;
        foreach (var point in form.ControlPoints)
            if (!(Math.Abs(point.X) <= 64 && Math.Abs(point.Y) <= 64 && Math.Abs(point.Z) <= 64))
                return false;
        // On this minor continuation the absolute Bernstein basis sum is below 1.001 and the
        // weight stays above .49. The derivative bound is 32*sqrt(3)*64/2 < 2048 for these charts.
        return true;
    }

    private static bool HasClampedBezierCells(ReadOnlySpan<double> knots, int degree)
    {
        if (degree is < 1 or > 2)
            return false;
        for (var start = 0; start < knots.Length;)
        {
            var end = start + 1;
            while (end < knots.Length && knots[end] == knots[start])
                end++;
            var multiplicity = start == 0 || end == knots.Length ? degree + 1 : degree;
            if (end - start != multiplicity || (start != 0 && knots[start] - knots[start - 1] < 2))
                return false;
            start = end;
        }
        return true;
    }

    private static JsonElement ReadSavedSector()
    {
        const string file = "844-join-two-overlapping-swept-arc-walls.bodies.json.gz";
        const string hash = "767816EE73E0744BE9D7931843EACC68CE0A5E11CEF043A69A757D3C79572A73";
        using var input = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", file));
        if (System.Convert.ToHexString(SHA256.HashData(input)) != hash)
            throw new InvalidDataException("The saved #844 archive differs from the pin.");
        input.Position = 0;
        using var gzip = new GZipStream(input, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        return document.RootElement.GetProperty("b3").Clone();
    }
}
