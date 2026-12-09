using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NativeNonUnitEdgeCarrierTests
{
    private static readonly double[] Thirds = [0, 10d / 3, 20d / 3, 10];
    private static readonly double[] Quarters = [0, 2.5, 5, 7.5, 10];

    /// <summary>Retains the native sampling distinction while the portable curves, active clocks and lifted boundaries agree.</summary>
    [Test]
    public async Task Should_distinguish_native_nonunit_line_and_spline_after_portable_round_trip()
    {
        var file = WriteBox();
        var (line, edgeId) = ReadVariant(file, nonunit: true, spline: false);
        var (spline, _) = ReadVariant(file, nonunit: true, spline: true);
        var lineEdge = line.Edges[edgeId];
        var splineEdge = spline.Edges[edgeId];
        var lineCarrier = lineEdge.NativeCarrier ?? throw new InvalidOperationException("The native line must carry its known kind.");
        var splineCarrier = splineEdge.NativeCarrier ?? throw new InvalidOperationException("The native spline must carry its known kind.");
        await Assert.That(lineCarrier.Kind).IsEqualTo(NativeEdgeCarrierKind.BareLine);
        await Assert.That(splineCarrier.Kind).IsEqualTo(NativeEdgeCarrierKind.Spline);
        await Assert.That(lineCarrier.BareLineBasis).IsEqualTo(new SegmentRecord(new(0, 0, 4), new(1, 0, 4)));
        await Assert.That(splineCarrier.BareLineBasis).IsNull();
        await Assert.That(lineCarrier.FormFingerprint).IsEqualTo(splineCarrier.FormFingerprint);
        await Assert.That(lineEdge).IsNotEqualTo(lineEdge with { NativeCarrier = splineCarrier });
        await Assert.That(line.Edges.Count(edge => edge.NativeCarrier is not null)).IsEqualTo(1);
        await Assert.That(spline.Edges.Count(edge => edge.NativeCarrier is not null)).IsEqualTo(1);
        await Assert.That(lineEdge.CurveLabel is null && splineEdge.CurveLabel is null).IsTrue();
        await Assert.That(JsonSerializer.Serialize(lineEdge with { NativeCarrier = null }))
            .IsEqualTo(JsonSerializer.Serialize(splineEdge with { NativeCarrier = null }));

        foreach (var (record, expected) in new[] { (line, Thirds), (spline, Quarters) })
        {
            var imported = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
            imported.ValidateTopology(requireMatchingTrimParameters: true);
            var kernel = BrepConverter.ToKernel(imported, validateTopology: true);
            var roundTrip = BrepConverter.ToRecordWithRadialUses(kernel);
            await Assert.That(kernel.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(roundTrip.Edges[edgeId].NativeCarrier).IsEqualTo(record.Edges[edgeId].NativeCarrier);
            await CheckMesh(roundTrip, edgeId, expected);
        }

        var legacy = spline with { Edges = spline.Edges.SetItem(edgeId, splineEdge with { NativeCarrier = null }) };
        var legacyJson = JsonSerializer.Serialize(legacy);
        await Assert.That(legacyJson.Contains(nameof(EdgeRecord.NativeCarrier), StringComparison.Ordinal)).IsFalse();
        await CheckMesh(JsonSerializer.Deserialize<BrepRecord>(legacyJson)!, edgeId, Thirds);
    }

    /// <summary>Samples a native line on held vertices when its spatial carrier is offset within the authored zones.</summary>
    [Test]
    public async Task Should_use_held_line_endpoints_across_a_tolerated_native_curve_offset()
    {
        const double offset = 1d / 1024;
        var (source, edgeId) = ReadVariant(WriteBox(), nonunit: true, spline: false, lineOffset: offset);
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(source))!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var id = new BrepEdgeId(edgeId);
        var edge = body.GetEdge(id);
        await Assert.That(edge.IsNativeBareLine == true).IsTrue();
        await Assert.That(edge.Curve.Evaluate(5)).IsEqualTo(new Point3d(5, 0, 4 + offset));
        var owners = body.GetRadialEdgeUses(id).ToArray().Select(use => use.Face.Index).Distinct().Order().ToArray();
        await Assert.That(owners.Length).IsEqualTo(2);
        await CheckMesh(record, edgeId, Thirds, owners);
    }

    /// <summary>Remaps valid source kinds through rigid and similarity transforms and declines stale bindings.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_rebind_native_carrier_after_mapping_and_ignore_stale_geometry(bool spline)
    {
        var (source, edgeId) = ReadVariant(WriteBox(), nonunit: true, spline: spline);
        var kind = spline ? NativeEdgeCarrierKind.Spline : NativeEdgeCarrierKind.BareLine;
        var original = source.Edges[edgeId];
        var native = original.NativeCarrier ?? throw new InvalidOperationException("The ambiguous form requires native provenance.");
        var body = BrepConverter.ToKernel(source, validateTopology: true);
        var id = new BrepEdgeId(edgeId);
        var edge = body.GetEdge(id);
        var reboundKind = edge.WithNativeCarrier(spline);
        await Assert.That(edge.IsNativeBareLine).IsEqualTo((bool?)!spline);
        await Assert.That(reboundKind.IsNativeBareLine).IsEqualTo((bool?)spline);
        await Assert.That(edge.Equals(reboundKind) && edge.GetHashCode() == reboundKind.GetHashCode()).IsTrue();
        await Assert.That((edge with { Interval = new ParameterInterval(2, 9) }).IsNativeBareLine).IsNull();
        var replacement = new BSplineCurve(1, [new(0, 0, 4), new(20, 0, 4)], [0, 0, 10, 10]);
        await Assert.That((edge with { Curve = replacement }).IsNativeBareLine).IsNull();

        var translated = BrepConverter.ToRecordWithRadialUses(body.Translate(new(3, 2, 1)));
        var scaled = BrepConverter.ToRecordWithRadialUses(body.Scale(new(2, 2, 2)));
        foreach (var record in new[] { translated, scaled })
        {
            var mapped = record.Edges[edgeId].NativeCarrier ?? throw new InvalidOperationException("An affine map must rebind the known kind.");
            await Assert.That(mapped.Kind).IsEqualTo(kind);
            await Assert.That(mapped.FormFingerprint).IsNotEqualTo(native.FormFingerprint);
            await Assert.That(mapped.BareLineBasis is not null).IsEqualTo(!spline);
            var reloaded = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!, validateTopology: true);
            await Assert.That(reloaded.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(reloaded.GetEdge(id).IsNativeBareLine).IsEqualTo((bool?)!spline);
        }
        var stale = translated with
        {
            Edges = translated.Edges.SetItem(edgeId, translated.Edges[edgeId] with { NativeCarrier = native }),
        };
        var staleBody = BrepConverter.ToKernel(stale, validateTopology: true);
        await Assert.That(staleBody.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(staleBody.GetEdge(id).IsNativeBareLine).IsNull();
        await Assert.That(BrepConverter.ToRecordWithRadialUses(staleBody).Edges[edgeId].NativeCarrier).IsNull();
    }

    /// <summary>Keeps genuine unit-clock splines distinct from original bare lines without changing the original box bytes.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_tag_genuine_native_unit_affine_splines(bool rational)
    {
        var file = WriteBox();
        var line = BrepConverter.FromSolidCoreNative(file);
        var (spline, id) = ReadVariant(file, nonunit: false, spline: true, rational: rational);
        await Assert.That(line.Edges.All(edge => edge.NativeCarrier is null)).IsTrue();
        await Assert.That(line.Edges[id].Curve is SegmentRecord).IsTrue();
        await Assert.That(spline.Edges[id].Curve is HomogeneousSplineCurveRecord).IsEqualTo(rational);
        await Assert.That(spline.Edges.Count(edge => edge.NativeCarrier is not null)).IsEqualTo(1);
        var carrier = spline.Edges[id].NativeCarrier ?? throw new InvalidOperationException("The genuine spline must retain its native carrier kind.");
        await Assert.That(carrier.Kind).IsEqualTo(NativeEdgeCarrierKind.Spline);
        await Assert.That(carrier.BareLineBasis).IsNull();
        await Assert.That(file.Encode().SequenceEqual(BrepConverter.ToSolidCoreNative(line).Encode())).IsTrue();
        await CheckMesh(line, id, Thirds);
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(spline))!;
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetEdge(new(id)).IsNativeBareLine ?? true).IsFalse();
        await CheckMesh(portable, id, Quarters);
    }

    /// <summary>Re-emits an unchanged native frustum seam as a bare line and excludes a mismatched basis.</summary>
    [Test]
    public async Task Should_keep_native_frustum_line_spacing_across_unchanged_native_output()
    {
        var (native, _) = await SolidCoreReference.ReadRecord("native_geometry_import", "TEDTOOLKIT_NATIVE_GEOMETRY_IMPORT_REFERENCE", "cone-body");
        var source = BrepConverter.FromSolidCoreRecord(native);
        var seamId = Enumerable.Range(0, source.Edges.Length).Single(index => source.Edges[index].StartVertex != source.Edges[index].EndVertex);
        var seam = source.Edges[seamId];
        var carrier = seam.NativeCarrier ?? throw new InvalidOperationException("The archived seam must carry its line kind.");
        var basis = carrier.BareLineBasis ?? throw new InvalidOperationException("The unchanged seam must carry its native line basis.");
        await Assert.That(carrier.Kind).IsEqualTo(NativeEdgeCarrierKind.BareLine);
        await Assert.That(seam.End).IsEqualTo(Math.BitDecrement(4));

        var file = BrepConverter.ToSolidCoreNative(source);
        var reopened = BrepConverter.FromSolidCoreNative(file);
        var reopenedId = Enumerable.Range(0, reopened.Edges.Length)
            .Single(index => reopened.Edges[index].StartVertex != reopened.Edges[index].EndVertex);
        await Assert.That(JsonElement.DeepEquals(file.Solid.GetProperty("edges")[reopenedId].GetProperty("curve"),
            native.GetProperty("edges")[seamId].GetProperty("curve"))).IsTrue();
        await Assert.That(reopened.Edges[reopenedId].NativeCarrier).IsEqualTo(carrier);
        await Assert.That(reopened.Edges[reopenedId].End).IsEqualTo(seam.End);
        await CheckSeamSpacing(source, seamId, [0, 1d / 3, 2d / 3, 1]);
        await CheckSeamSpacing(reopened, reopenedId, [0, 1d / 3, 2d / 3, 1]);

        var wrongBasis = basis with { End = basis.End with { X = basis.End.X + 1 } };
        var changed = source with { Edges = source.Edges.SetItem(seamId,
            seam with { NativeCarrier = carrier with { BareLineBasis = wrongBasis } }) };
        var normalized = BrepConverter.ToSolidCoreNative(changed);
        await Assert.That(normalized.Solid.GetProperty("edges")[reopenedId].GetProperty("curve").GetProperty("kind").GetString())
            .IsEqualTo("spline");
        var knownSpline = BrepConverter.FromSolidCoreNative(normalized);
        await Assert.That(knownSpline.Edges[reopenedId].NativeCarrier?.Kind).IsEqualTo((NativeEdgeCarrierKind?)NativeEdgeCarrierKind.Spline);
        await Assert.That(knownSpline.Edges[reopenedId].NativeCarrier?.BareLineBasis).IsNull();
        await CheckSeamSpacing(knownSpline, reopenedId, [0, .25, .5, .75, 1]);
        await Assert.That(normalized.Encode().SequenceEqual(BrepConverter.ToSolidCoreNative(knownSpline).Encode())).IsTrue();
    }

    /// <summary>Writes the held spline when the original line basis cancels beyond the native geometry budget.</summary>
    [Test]
    public async Task Should_keep_the_spline_when_native_line_evaluation_loses_precision()
    {
        const double origin = -999999999999d;
        const double basisEnd = -999999999997.9999d;
        const double first = 999877944585.8425d;
        const double last = 999877944595.8413d;
        var slope = basisEnd - origin;
        var x0 = Math.FusedMultiplyAdd(first, slope, origin);
        var x1 = Math.FusedMultiplyAdd(last, slope, origin);
        var surface = new BSplineSurface(1, 1, [new(x0, 0, 0), new(x0, 4, 0), new(x1, 0, 0), new(x1, 4, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(surface, tolerance: 1e-5);
        var file = BrepConverter.ToSolidCoreNative(BrepConverter.ToRecordWithRadialUses(sheet));
        var native = JsonNode.Parse(file.Solid.GetRawText())!;
        var edge = native["edges"]![0]!;
        edge["curve"] = new JsonObject
        {
            ["kind"] = "line",
            ["start"] = new JsonArray(origin, 0d, 0d),
            ["end"] = new JsonArray(basisEnd, 0d, 0d),
        };
        edge["interval"] = new JsonArray(first, last);
        var use = edge["uses"]![0]!;
        native["faces"]![use["face"]!.GetValue<int>()]!["loops"]![use["loop"]!.GetValue<int>()]!
            ["edges"]![use["position"]!.GetValue<int>()]!["pcurve"]!["knots"] = new JsonArray(first, first, last, last);
        using var document = JsonDocument.Parse(native.ToJsonString());
        var imported = BrepConverter.FromSolidCoreRecord(document.RootElement);
        var line = imported.Edges[0];
        var carrier = line.NativeCarrier ?? throw new InvalidOperationException("The fixture must import as a known bare line.");
        var basis = carrier.BareLineBasis ?? throw new InvalidOperationException("The fixture's basis must reproduce the managed form.");
        var held = BrepConverter.ToKernel(imported, validateTopology: true);
        await Assert.That(held.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(line.Curve is SplineCurveRecord { Controls: [var a, var b] } && a.X == x0 && b.X == x1).IsTrue();
        await Assert.That(held.TryBoundEdgeTrimGap(new(0), 1e-9, out _)).IsTrue();
        var product = first * slope;
        await Assert.That(Math.Abs(origin + product - x0)).IsGreaterThan(1e-6);
        await Assert.That(SolidCoreGeometryWriter.NativeBareLineFits(line, basis, held.Tolerance)).IsFalse();

        var written = BrepConverter.ToSolidCoreNative(imported);
        var raw = written.Solid.GetProperty("edges")[0];
        await Assert.That(raw.GetProperty("curve").GetProperty("kind").GetString()).IsEqualTo("spline");
        await Assert.That((raw.GetProperty("interval")[0].GetDouble(), raw.GetProperty("interval")[1].GetDouble())).IsEqualTo((first, last));
        var reopened = BrepConverter.FromSolidCoreNative(written);
        await Assert.That(reopened.Edges[0].NativeCarrier?.Kind).IsEqualTo((NativeEdgeCarrierKind?)NativeEdgeCarrierKind.Spline);
        await Assert.That(reopened.Vertices.SequenceEqual(imported.Vertices)).IsTrue();
        await Assert.That(reopened.Edges[0].Curve is SplineCurveRecord reopenedSpline && line.Curve is SplineCurveRecord inputSpline &&
            reopenedSpline.Controls.SequenceEqual(inputSpline.Controls)).IsTrue();
        var rebuilt = BrepConverter.ToKernel(reopened, validateTopology: true);
        await Assert.That(rebuilt.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    private static SolidCoreNativeBrepFile WriteBox() => BrepConverter.ToSolidCoreNative(
        BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4)));

    private static (BrepRecord Record, int Edge) ReadVariant(SolidCoreNativeBrepFile file, bool nonunit, bool spline,
        double lineOffset = 0, bool rational = false)
    {
        var native = JsonNode.Parse(file.Solid.GetRawText())!;
        var edges = native["edges"]!.AsArray();
        var id = Enumerable.Range(0, edges.Count).Single(index =>
        {
            var candidate = edges[index]!["curve"]!;
            var a = candidate["start"]!;
            var b = candidate["end"]!;
            return a[1]!.GetValue<double>() == 0 && b[1]!.GetValue<double>() == 0 &&
                a[2]!.GetValue<double>() == 4 && b[2]!.GetValue<double>() == 4;
        });
        var edge = edges[id]!;
        var line = edge["curve"]!;
        var end = nonunit ? 10d : 1d;
        if (spline && rational)
            edge["curve"] = new JsonObject
            {
                ["kind"] = "rational_spline",
                ["knots"] = new JsonArray(0d, 0d, end, end),
                ["homogeneous"] = new JsonArray(ScaleHomogeneous(line["start"]!), ScaleHomogeneous(line["end"]!)),
            };
        else if (spline)
            edge["curve"] = new JsonObject
            {
                ["kind"] = "spline",
                ["knots"] = new JsonArray(0d, 0d, end, end),
                ["points"] = new JsonArray(line["start"]!.DeepClone(), line["end"]!.DeepClone()),
            };
        else if (nonunit)
            line["end"]![0] = 1;

        if (lineOffset != 0)
        {
            const double nativeBand = .0625;
            native["tolerance"] = nativeBand;
            foreach (var vertex in native["vertices"]!.AsArray())
                vertex!["tolerance"] = nativeBand;
            foreach (var item in edges)
                item!["tolerance"] = nativeBand;
            line["start"]![2] = 4 + lineOffset;
            line["end"]![2] = 4 + lineOffset;
        }

        if (nonunit)
        {
            edge["interval"] = new JsonArray(0d, end);
            foreach (var item in edge["uses"]!.AsArray())
            {
                var use = item!;
                var face = use["face"]!.GetValue<int>();
                var loop = use["loop"]!.GetValue<int>();
                var position = use["position"]!.GetValue<int>();
                native["faces"]![face]!["loops"]![loop]!["edges"]![position]!["pcurve"]!["knots"] =
                    new JsonArray(0d, 0d, end, end);
            }
        }
        using var document = JsonDocument.Parse(native.ToJsonString());
        return (BrepConverter.FromSolidCoreRecord(document.RootElement), id);

        static JsonArray ScaleHomogeneous(JsonNode point) => new(
            2 * point[0]!.GetValue<double>(), 2 * point[1]!.GetValue<double>(), 2 * point[2]!.GetValue<double>(), 2d);
    }

    private static async Task CheckMesh(BrepRecord record, int edge, double[] expected, int[]? owners = null)
    {
        var options = new BrepTessellationOptions(.01, maximumEdgeLength: 4);
        var direct = BrepTessellator.Tessellate(record, options);
        var prepared = BrepTessellator.Prepare(record, options).Evaluate();
        await Assert.That(direct.Vertices.SequenceEqual(prepared.Vertices)).IsTrue();
        await Assert.That(direct.Triangles.SequenceEqual(prepared.Triangles)).IsTrue();
        await Assert.That(direct.EdgeVertices[edge].SequenceEqual(prepared.EdgeVertices[edge])).IsTrue();
        var held = direct.EdgeVertices[edge];
        await Assert.That(held.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < expected.Length; i++)
        {
            var point = direct.Vertices[held[i]];
            await Assert.That(point.X).IsEqualTo(expected[i]).Within(1e-12);
            await Assert.That((point.Y, point.Z)).IsEqualTo((0d, 4d));
        }
        if (owners is not null)
        {
            foreach (var (a, b) in held.Zip(held.Skip(1)))
            {
                var forward = direct.Triangles.Where(triangle => HasSide(triangle, a, b)).Select(triangle => triangle.Face).ToArray();
                var backward = direct.Triangles.Where(triangle => HasSide(triangle, b, a)).Select(triangle => triangle.Face).ToArray();
                await Assert.That((forward.Length, backward.Length)).IsEqualTo((1, 1));
                await Assert.That(forward.Concat(backward).Order().SequenceEqual(owners)).IsTrue();
            }
        }
        await Assert.That(direct.IsManifoldSolid()).IsTrue();
        await Assert.That(direct.GetSurfaceArea()).IsEqualTo(248d).Within(1e-9);
        await Assert.That(direct.GetSignedVolume()).IsEqualTo(240d).Within(1e-9);

        static bool HasSide(MeshTriangle triangle, int from, int to) =>
            (triangle.A == from && triangle.B == to) || (triangle.B == from && triangle.C == to) ||
            (triangle.C == from && triangle.A == to);
    }

    private static async Task CheckSeamSpacing(BrepRecord record, int edge, double[] expected)
    {
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.05, maximumEdgeLength: 1.5));
        var nodes = mesh.EdgeVertices[edge];
        await Assert.That(mesh.IsManifoldSolid()).IsTrue();
        await Assert.That(nodes.Length).IsEqualTo(expected.Length);
        var first = mesh.Vertices[nodes[0]].Z;
        var length = mesh.Vertices[nodes[^1]].Z - first;
        for (var i = 0; i < nodes.Length; i++)
            await Assert.That((mesh.Vertices[nodes[i]].Z - first) / length).IsEqualTo(expected[i]).Within(1e-12);
    }
}
