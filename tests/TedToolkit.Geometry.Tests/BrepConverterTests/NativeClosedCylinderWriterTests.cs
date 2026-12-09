// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the closed cylinder from the native_binary_brep.rs capture.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeClosedCylinderWriterTests
{
    /// <summary>Writes a fresh cylinder's full wall, two caps, matched trim clocks and separate seam occurrences.</summary>
    [Test]
    [Arguments("origin")]
    [Arguments("tipped")]
    [Arguments("oblique")]
    public async Task Should_write_a_fresh_capped_cylinder_with_exact_native_carriers(string placement)
    {
        var frame = ReadFixtureFrame(placement);
        var input = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(frame, 2, 3));
        await Assert.That(input.Faces.Count(face => face.Plane is not null)).IsEqualTo(0);
        await CheckRoundTrip(input, frame, preserveBoundaries: placement != "origin");
    }

    /// <summary>Re-exports a fractional-origin seam whose native line evaluation rounds its upper endpoint.</summary>
    [Test]
    public async Task Should_reexport_a_length_clock_seam_with_a_rounded_native_endpoint()
    {
        var frame = Frame3d.Identity.Translate(new(0, 0, 4.0 / 997));
        var input = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(frame, 2, 2));
        var output = await CheckRoundTrip(input, frame, preserveBoundaries: false, height: 2);
        var restored = BrepConverter.FromSolidCoreNative(output);
        var seam = restored.Edges.Single(edge => edge.StartVertex != edge.EndVertex);
        var line = (SplineCurveRecord)seam.Curve;
        await Assert.That(line.Controls[^1]).IsNotEqualTo(restored.Vertices[seam.EndVertex!.Value].Point);
    }

    /// <summary>Re-exports the archived native cylinder with its own UV domains, radial order and conic spline clocks.</summary>
    [Test]
    public async Task Should_reexport_a_native_capped_cylinder_with_its_authored_clocks()
    {
        var (wire, _) = await SolidCoreReference.ReadRecord("native_binary_brep", "TEDTOOLKIT_NATIVE_BINARY_BREP_REFERENCE", "cylinder-wire");
        var source = SolidCoreNativeBrepFile.Decode(System.Convert.FromHexString(wire.GetString()!));
        var input = BrepConverter.FromSolidCoreNative(source);
        var output = await CheckRoundTrip(input, Frame3d.Identity, preserveBoundaries: true);
        var prior = source.Solid.GetProperty("faces").EnumerateArray().ToArray();
        var written = output.Solid.GetProperty("faces").EnumerateArray().ToArray();
        for (var i = 0; i < prior.Length; i++)
            await Assert.That(ReadRangeValues(written[i]).SequenceEqual(ReadRangeValues(prior[i]))).IsTrue();
        var oldEdges = source.Solid.GetProperty("edges").EnumerateArray().ToArray();
        var newEdges = output.Solid.GetProperty("edges").EnumerateArray().ToArray();
        for (var i = 0; i < oldEdges.Length; i++)
        {
            await Assert.That(newEdges[i].GetProperty("uses").GetRawText()).IsEqualTo(oldEdges[i].GetProperty("uses").GetRawText());
            await Assert.That(ReadFloatArray(newEdges[i].GetProperty("interval")).SequenceEqual(ReadFloatArray(oldEdges[i].GetProperty("interval")))).IsTrue();
        }
    }

    /// <summary>Refuses a label whose radius disagrees with the unchanged full-cylinder cache and clocks.</summary>
    [Test]
    public async Task Should_refuse_a_cylinder_with_a_mismatched_native_radius()
    {
        var input = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3));
        var faces = input.Faces.Select(face => face.SurfaceLabel is CylinderSurfaceRecord cylinder
            ? face with { SurfaceLabel = cylinder with { Radius = 2.001 } } : face);
        var changed = input with { Faces = [.. faces] };
        await Assert.That(() => BrepConverter.ToSolidCoreNative(changed)).Throws<NotSupportedException>();
    }

    /// <summary>Refuses analytic frame axes that the native record cannot adopt with their stored lengths.</summary>
    [Test]
    public async Task Should_refuse_a_managed_frame_outside_the_native_axis_bound()
    {
        var input = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3));
        var length = 1 + 16 * (Math.BitIncrement(1) - 1);
        var faces = input.Faces.Select(face => face.SurfaceLabel is CylinderSurfaceRecord cylinder
            ? face with { SurfaceLabel = cylinder with { Frame = cylinder.Frame with { XAxis = new(length, 0, 0) } } } : face);
        var changed = input with { Faces = [.. faces] };
        await Assert.That(() => BrepConverter.ToSolidCoreNative(changed)).Throws<NotSupportedException>();
    }

    private static async Task<SolidCoreNativeBrepFile> CheckRoundTrip(BrepRecord input, Frame3d frame, bool preserveBoundaries, double height = 3)
    {
        var file = BrepConverter.ToSolidCoreNative(input, preserveBoundaries);
        var bytes = file.Encode();
        var decoded = SolidCoreNativeBrepFile.Decode(bytes);
        var solid = decoded.Solid;
        await Assert.That(UsesNativePropertyOrder(decoded.Payload)).IsTrue();
        await Assert.That(decoded.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsEqualTo(preserveBoundaries);
        var regions = solid.GetProperty("regions");
        await Assert.That(regions.GetArrayLength()).IsEqualTo(2);
        await Assert.That(solid.GetProperty("shells").GetArrayLength()).IsEqualTo(1);
        foreach (var region in regions.EnumerateArray())
        {
            await Assert.That(region.GetProperty("void").GetBoolean()).IsFalse();
            await Assert.That(region.GetProperty("shells").GetArrayLength()).IsEqualTo(1);
            await Assert.That(region.GetProperty("shells")[0].GetInt32()).IsEqualTo(0);
        }
        var faces = solid.GetProperty("faces").EnumerateArray().ToArray();
        var edges = solid.GetProperty("edges").EnumerateArray().ToArray();
        await Assert.That((faces.Length, edges.Length, solid.GetProperty("vertices").GetArrayLength())).IsEqualTo((3, 3, 2));
        var wall = Array.FindIndex(faces, face => Kind(face, "surface") == "cylinder");
        await Assert.That(wall).IsGreaterThanOrEqualTo(0);
        await Assert.That(Kind(faces[wall], "nurbs")).IsEqualTo("rational_spline");
        await Assert.That(ReadRangeValues(faces[wall]).SequenceEqual(new[] { 0, 2 * Math.Tau, 0, height })).IsTrue();
        var wallTrims = faces[wall].GetProperty("loops")[0].GetProperty("edges");
        await Assert.That(wallTrims.GetArrayLength()).IsEqualTo(4);
        var seam = Array.FindIndex(edges, edge => Kind(edge, "curve") == "line");
        await Assert.That(seam).IsGreaterThanOrEqualTo(0);
        await Assert.That(ReadFloatArray(edges[seam].GetProperty("interval")).SequenceEqual(new[] { 0d, height })).IsTrue();
        var seamUses = edges[seam].GetProperty("uses");
        await Assert.That(seamUses.GetArrayLength()).IsEqualTo(2);
        var positions = new int[2];
        for (var use = 0; use < seamUses.GetArrayLength(); use++)
        {
            var occurrence = seamUses[use];
            var position = occurrence.GetProperty("position").GetInt32();
            positions[use] = position;
            await Assert.That(occurrence.GetProperty("face").GetInt32()).IsEqualTo(wall);
            await Assert.That(wallTrims[position].GetProperty("edge").GetInt32()).IsEqualTo(seam);
            await Assert.That(ReadFloatArray(wallTrims[position].GetProperty("pcurve").GetProperty("knots"))
                .SequenceEqual(new[] { 0d, 0d, height, height })).IsTrue();
        }
        await Assert.That(positions[0]).IsNotEqualTo(positions[1]);
        await Assert.That(seamUses[0].GetProperty("upper").GetBoolean()).IsNotEqualTo(seamUses[1].GetProperty("upper").GetBoolean());

        for (var i = 0; i < faces.Length; i++)
        {
            if (i == wall)
                continue;
            await Assert.That(Kind(faces[i], "surface")).IsEqualTo("plane");
            var cap = faces[i].GetProperty("loops")[0].GetProperty("edges");
            await Assert.That(cap.GetArrayLength()).IsEqualTo(1);
            await Assert.That(Kind(cap[0], "pcurve")).IsEqualTo("rational_spline");
            var edge = edges[cap[0].GetProperty("edge").GetInt32()];
            await Assert.That(Kind(edge, "curve")).IsEqualTo("circle");
            await Assert.That(Kind(edge, "nurbs")).IsEqualTo("rational_spline");
            await Assert.That(edge.GetProperty("vertices")[0].GetInt32()).IsEqualTo(edge.GetProperty("vertices")[1].GetInt32());
            await Assert.That(ReadFloatArray(edge.GetProperty("interval")).SequenceEqual(new[] { 0d, 2 * Math.Tau })).IsTrue();
        }

        var restored = BrepConverter.FromSolidCoreNative(decoded);
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(4 * height * Math.PI).Within(1e-6);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(4 * (height + 2) * Math.PI).Within(1e-6);
        await Assert.That(body.ClassifyPoint(frame.ToWorld(new Point3d(0, 0, height / 2)), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(frame.ToWorld(new Point3d(-3, 0, height / 2)), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var face = body.GetFace(new(i));
            var uses = body.GetLoop(face.Loops[0]).Edges.ToArray();
            foreach (var use in uses)
                foreach (var station in new[] { 0, .125, .37, .5, .83, 1 })
                {
                    var uv = body.EvaluateParameterCurve(use, station);
                    var a = face.Surface.Evaluate(uv.X, uv.Y);
                    var b = body.EvaluateEdgeUse(use, station);
                    await Assert.That(double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z)).IsLessThan(1e-10);
                }
        }
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(restored, preserveBoundaries).Encode())).IsTrue();
        return decoded;
    }

    private static Frame3d ReadFixtureFrame(string placement)
    {
        if (placement == "origin")
            return Frame3d.Identity;
        var oblique = placement == "oblique";
        var origin = new Point3d(7, -8, oblique ? 0 : 9);
        var x = oblique ? new Vector3d(.6, .8, 0) : new(0, 1, 0);
        var y = oblique ? new Vector3d(-.8, .6, 0) : new(0, 0, 1);
        if (!Frame3d.TryCreate(origin, x, y, out var frame))
            throw new InvalidOperationException("The placed cylinder fixture frame is invalid.");
        return frame;
    }

    private static bool UsesNativePropertyOrder(JsonElement value)
    {
        if (value.ValueKind == JsonValueKind.Array)
            return value.EnumerateArray().All(UsesNativePropertyOrder);
        if (value.ValueKind != JsonValueKind.Object)
            return true;
        var fields = value.EnumerateObject().ToArray();
        var names = fields.Select(field => field.Name).ToArray();
        return names.SequenceEqual(names.Order(StringComparer.Ordinal)) && fields.All(field => UsesNativePropertyOrder(field.Value));
    }

    private static string Kind(JsonElement item, string property) => item.GetProperty(property).GetProperty("kind").GetString()!;

    private static IEnumerable<double> ReadRangeValues(JsonElement face) =>
        face.GetProperty("domain").EnumerateArray().SelectMany(ReadFloatArray);

    private static IEnumerable<double> ReadFloatArray(JsonElement values) => values.EnumerateArray().Select(item => item.GetDouble());
}
