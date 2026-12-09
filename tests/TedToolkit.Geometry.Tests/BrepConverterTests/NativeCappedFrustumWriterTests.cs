// Adapts solidcore-convert/tests/brep.rs::every_primitive_goes_round_unchanged.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeCappedFrustumWriterTests
{
    /// <summary>Writes the pinned shrinking frustum and a growing frustum on a placed frame.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_write_two_distinct_round_rims_and_the_straight_seam(bool placedGrowing)
    {
        var frame = Frame3d.Identity.Translate(new(1, 2, 3));
        if (placedGrowing && !Frame3d.TryCreate(new(1, 2, 3), new(0, 1, 0), new(0, 0, 1), out frame))
            throw new InvalidOperationException("The cardinal test placement is invalid.");
        var (lower, upper) = placedGrowing ? (4d, 10d) : (10d, 4d);
        var source = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCone(frame, lower, upper, 20));

        var file = await CheckNativeRoundTrip(source, lower, upper, 20);

        await Assert.That(file.Solid.GetProperty("edges").EnumerateArray().All(edge =>
            edge.GetProperty("interval")[0].GetDouble() == 0 && edge.GetProperty("interval")[1].GetDouble() == 1)).IsTrue();
    }

    /// <summary>Retains the archived two rim labels, six trims and non-unit seam clock in SCBREP05.</summary>
    [Test]
    public async Task Should_preserve_the_archived_cone_and_unscaled_trim_clocks()
    {
        var native = await ReadArchivedCone();
        var source = BrepConverter.FromSolidCoreRecord(native);
        var archivedRims = source.Edges.Select(edge => edge.CurveLabel).OfType<CircleRecord>().ToArray();

        var file = await CheckNativeRoundTrip(source, 3, 1.5, 4);

        foreach (var field in new[] { "regions", "shells", "vertices" })
            await Assert.That(JsonElement.DeepEquals(native.GetProperty(field), file.Solid.GetProperty(field))).IsTrue().Because(field);
        var rawEdges = native.GetProperty("edges").EnumerateArray();
        var writtenEdges = file.Solid.GetProperty("edges").EnumerateArray();
        foreach (var (raw, written) in rawEdges.Zip(writtenEdges))
        foreach (var field in new[] { "interval", "vertices", "uses" })
            await Assert.That(JsonElement.DeepEquals(raw.GetProperty(field), written.GetProperty(field))).IsTrue().Because(field);
        foreach (var (raw, written) in native.GetProperty("faces").EnumerateArray().Zip(file.Solid.GetProperty("faces").EnumerateArray()))
        foreach (var field in new[] { "surface", "domain", "loops" })
            await Assert.That(JsonElement.DeepEquals(raw.GetProperty(field), written.GetProperty(field))).IsTrue().Because(field);
        var readback = BrepConverter.FromSolidCoreNative(file);
        await Assert.That(readback.Edges.Select(edge => edge.CurveLabel).OfType<CircleRecord>().SequenceEqual(archivedRims)).IsTrue();
        await Assert.That(readback.Edges.Single(edge => edge.StartVertex != edge.EndVertex).End).IsEqualTo(Math.BitDecrement(4));
    }

    /// <summary>Refuses a cone label which does not describe its complete held wall.</summary>
    [Test]
    public async Task Should_refuse_an_incompatible_radius_without_changing_the_input()
    {
        var original = BrepConverter.FromSolidCoreRecord(await ReadArchivedCone());
        var bad = original with
        {
            Faces = [.. original.Faces.Select(face => face.SurfaceLabel is ConeSurfaceRecord cone
                ? face with { SurfaceLabel = cone with { RadiusAtOrigin = 3.125 } }
                : face)],
        };
        var originalJson = JsonSerializer.Serialize(bad);

        await Assert.That(() => BrepConverter.ToSolidCoreNative(bad)).Throws<NotSupportedException>();

        await Assert.That(JsonSerializer.Serialize(bad)).IsEqualTo(originalJson);
    }

    /// <summary>Refuses a displaced cap pcurve that passes ordinary modeling tolerance but exceeds the writer's absolute lift bound.</summary>
    [Test]
    public async Task Should_refuse_a_cap_trim_outside_the_native_lift_budget()
    {
        var original = BrepConverter.FromSolidCoreRecord(await ReadArchivedCone());
        var cap = original.Faces.First(face => face.Plane is not null);
        var index = cap.Loops[0];
        var loop = original.Loops[index];
        var trim = loop.Trims[0];
        var pcurve = (HomogeneousSplineCurve2dRecord)trim.ParameterCurve;
        const double shift = 5e-9;
        var moved = pcurve with
        {
            Controls = [.. pcurve.Controls.Select(control => control with
            {
                Numerator = control.Numerator with { X = control.Numerator.X + shift * control.Weight },
            })],
        };
        var record = original with { Loops = original.Loops.SetItem(index, loop with { Trims = [trim with { ParameterCurve = moved }] }) };
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        await Assert.That(() => BrepConverter.ToSolidCoreNative(record)).Throws<NotSupportedException>();
    }

    /// <summary>Keeps the existing cylinder path and refuses a partial frustum with radial planar faces.</summary>
    [Test]
    public async Task Should_keep_the_ordinary_cylinder_and_refuse_a_partial_frustum()
    {
        var cylinder = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3));
        var sector = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCone(Frame3d.Identity, 4, 2, 20, 0, 90));

        var bytes = BrepConverter.ToSolidCoreNative(cylinder).Encode();
        var decoded = SolidCoreNativeBrepFile.Decode(bytes);
        var reopened = BrepConverter.FromSolidCoreNative(decoded);

        await Assert.That(reopened.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord)).IsEqualTo(1);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(reopened).Encode())).IsTrue();
        await Assert.That(() => BrepConverter.ToSolidCoreNative(sector)).Throws<NotSupportedException>();
    }

    private static async Task<SolidCoreNativeBrepFile> CheckNativeRoundTrip(BrepRecord source, double lower, double upper, double height)
    {
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var bytes = BrepConverter.ToSolidCoreNative(source, preserveBoundaries: true).Encode();
        var file = SolidCoreNativeBrepFile.Decode(bytes);
        var reopened = BrepConverter.FromSolidCoreNative(file);
        reopened.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(reopened, validateTopology: true);
        var expectedVolume = Math.PI * height * (lower * lower + lower * upper + upper * upper) / 3;
        var expectedArea = Math.PI * ((lower + upper) * Math.Sqrt(height * height + (upper - lower) * (upper - lower)) +
            lower * lower + upper * upper);
        var label = reopened.Faces.Select(face => face.SurfaceLabel).OfType<ConeSurfaceRecord>().Single();
        var rims = reopened.Edges.Select(edge => edge.CurveLabel).OfType<CircleRecord>().Select(circle => circle.Radius).Order().ToArray();

        await Assert.That(file.Solid.GetProperty("version").GetInt32()).IsEqualTo(5);
        await Assert.That(file.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That((body.Shells.Length, body.Regions.Length)).IsEqualTo((2, 2));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(expectedVolume).Within(2e-7);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(expectedArea).Within(2e-7);
        await Assert.That(label.RadiusAtOrigin).IsEqualTo(lower);
        await Assert.That(label.HalfAngleRadians).IsEqualTo(Math.Atan2(upper - lower, height)).Within(1e-14);
        await Assert.That(rims.Length).IsEqualTo(2);
        await Assert.That(rims[0]).IsEqualTo(Math.Min(lower, upper)).Within(1e-12);
        await Assert.That(rims[1]).IsEqualTo(Math.Max(lower, upper)).Within(1e-12);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(reopened, preserveBoundaries: true).Encode())).IsTrue();

        for (var index = 0; index < reopened.Edges.Length; index++)
        {
            var edgeId = new BrepEdgeId(index);
            var edge = body.GetEdge(edgeId);
            var uses = body.GetRadialEdgeUses(edgeId).ToArray();
            await Assert.That(uses.Length).IsEqualTo(2);
            if (edge.StartVertex != edge.EndVertex)
            {
                await Assert.That(body.TryBoundEdgeTrimGap(edgeId, 1e-9, out var seamGap)).IsTrue();
                await Assert.That(seamGap).IsLessThanOrEqualTo(1e-9);
            }
            // Compare authored UVs to the same intrinsic edge stations on both radial uses, including quarter knots.
            foreach (var use in uses)
            {
                var face = body.GetFace(use.Face);
                var trim = body.GetLoopTrim(new(use.Face, false), face.Loops[use.LoopIndex], use.TrimIndex);
                var maximumGap = 0d;
                for (var station = 0; station <= 16; station++)
                {
                    var t = edge.Interval.Evaluate(station / 16d);
                    var uv = trim.ParameterCurve.Evaluate(t);
                    var point = face.Plane is { } plane ? plane.Evaluate(uv.X, uv.Y) : face.Surface.Evaluate(uv.X, uv.Y);
                    var other = edge.Curve.Evaluate(t);
                    maximumGap = Math.Max(maximumGap, point.OffsetFrom(other).Length);
                }
                await Assert.That(maximumGap).IsLessThanOrEqualTo(1e-10);
            }
        }
        return file;
    }

    private static async Task<JsonElement> ReadArchivedCone()
    {
        var (native, _) = await SolidCoreReference.ReadRecord("native_geometry_import", "TEDTOOLKIT_NATIVE_GEOMETRY_IMPORT_REFERENCE", "cone-body");
        return native;
    }
}
