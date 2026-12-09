using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class SizedChamferTests
{
    private const string Fixture = "native_sized_chamfer";
    private const string Reference = "TEDTOOLKIT_SIZED_CHAMFER_REFERENCE";

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_prepare_tangent_arcs_together_and_continue_a_pick_across_the_seam(bool pickBoth, bool differentSizes)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "tilted-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var rim = Array.ConvertAll(native["tilted-ridge"], index => new BrepEdgeId((int)index));
        var cap = new BrepFaceId((int)native["tilted-unfold"][0]);
        var size = ChamferSize.FromSetbacks(1, 2);
        BrepChamferRequest[] requests = pickBoth
            ? [new(rim[0], cap, size), new(rim[1], cap, differentSizes ? ChamferSize.FromSetbacks(1, 1) : size)]
            : [new(rim[0], cap, size)];
        await Assert.That(body.TryPrepareChamfers(requests, out var preparations)).IsTrue();
        await Assert.That(preparations.Length).IsEqualTo(rim.Length);
        var wanted = native[differentSizes ? "tilted-chain-mixed" : "tilted-chain"];
        for (var i = 0; i < rim.Length; i++)
        {
            var prepared = preparations[i];
            await Assert.That(prepared.Edge).IsEqualTo(rim[i]);
            await Assert.That(prepared.FirstSupport).IsEqualTo(cap);
            await Assert.That(prepared.FirstNormalOffset).IsEqualTo(wanted[2 * i]).Within(3e-4);
            await Assert.That(prepared.SecondNormalOffset).IsEqualTo(wanted[2 * i + 1]).Within(3e-4);
        }
        if (!differentSizes)
        {
            await Assert.That(preparations[0].Definition).IsEqualTo(preparations[1].Definition);
            await Assert.That(body.TryGetChamferSupports(rim[0], out var supports)).IsTrue();
            await Assert.That(preparations[0].Definition!.WedgeAngleRadians).IsGreaterThan(supports.WedgeAngleRadians);
        }
    }

    [Test]
    [Arguments("box")]
    [Arguments("cylinder")]
    [Arguments("tilted")]
    public async Task Should_match_the_native_support_normals_and_bound_the_interior_wedge(string shape)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{shape}-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        foreach (var (index, expected) in native[$"{shape}-ridge"].Zip(native[$"{shape}-supports"].Chunk(11)))
        {
            var edge = new BrepEdgeId((int)index);
            await Assert.That(body.TryGetChamferSupports(edge, out var supports)).IsTrue();
            foreach (var offset in new[] { 0, 4 })
            {
                var id = new BrepFaceId((int)expected[offset]);
                await Assert.That(id == supports.First || id == supports.Second).IsTrue();
                var measured = id == supports.First ? supports.FirstOutwardNormal : supports.SecondOutwardNormal;
                var normal = new Vector3d(expected[offset + 1], expected[offset + 2], expected[offset + 3]);
                await Assert.That(measured.Subtract(normal).Length).IsLessThan(1e-8).Because($"face {id.Index}: {measured}, native {normal}");
            }
            await Assert.That(supports.OutwardNormalAngleRadians).IsEqualTo(expected[8]).Within(1e-8);
            await Assert.That(supports.WedgeAngleRadians + supports.OutwardNormalAngleRadians).IsEqualTo(Math.PI).Within(1e-8);
            await Assert.That(body.TryBoundChamferWedge(edge, 2e-5, out var bound)).IsTrue();
            await Assert.That(bound.MaximumAngleRadians).IsEqualTo(expected[9]).Within(1e-4);
            await Assert.That(bound.IntervalCount).IsGreaterThan(0);
            await Assert.That(bound.IntervalCount).IsLessThanOrEqualTo(4096);

            var entity = body.GetEdge(edge);
            var radial = body.GetRadialEdgeUses(edge).ToArray();
            var faceA = new BrepFaceUse(radial[0].Face, body.GetFace(radial[0].Face).FirstSideIsReversed);
            var faceB = new BrepFaceUse(radial[1].Face, body.GetFace(radial[1].Face).FirstSideIsReversed);
            for (var i = 0; i <= 64; i++)
            {
                var parameter = entity.Interval.Evaluate(i / 64d);
                await Assert.That(body.TryGetEdgeUseBinormal(radial[0], parameter, faceA, out var a)).IsTrue();
                await Assert.That(body.TryGetEdgeUseBinormal(radial[1], parameter, faceB, out var b)).IsTrue();
                var angle = Math.Acos(Math.Clamp(a.Binormal.Dot(b.Binormal), -1, 1));
                await Assert.That(angle).IsLessThanOrEqualTo(bound.MaximumAngleRadians + 1e-10);
            }
        }
    }

    /// <summary>Reports the open angle limit on the original support of the saved oversized chamfer request.</summary>
    [Test]
    public async Task Should_report_the_open_chamfer_angle_limit_on_the_saved_support()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "box-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var before = JsonSerializer.Serialize(BrepConverter.ToRecord(body));
        var edge = new BrepEdgeId((int)native["box-ridge"][0]);
        var captured = native["box-angle-too-large"];
        var face = new BrepFaceId((int)captured[0]);
        var openBound = Math.PI - native["box-supports"][8];

        await Assert.That(captured[1]).IsEqualTo(0);
        foreach (var angle in new[] { 2.2, openBound })
        {
            var size = ChamferSize.FromDistanceAndAngle(1.2, angle);
            var success = body.TryPrepareChamfer(edge, face, size, out var preparation, out var refusal);
            await Assert.That(success).IsFalse();
            await Assert.That(preparation.Definition).IsNull();
            await Assert.That(refusal.HasValue).IsTrue();
            var reason = refusal.GetValueOrDefault();
            await Assert.That(reason.Edge).IsEqualTo(edge);
            await Assert.That(reason.FirstSupport).IsEqualTo(face);
            await Assert.That(reason.RequestedAngleRadians).IsEqualTo(angle);
            await Assert.That(reason.ExclusiveUpperBoundRadians).IsEqualTo(openBound).Within(1e-12);
        }

        var admitted = body.TryPrepareChamfer(edge, face, ChamferSize.FromDistanceAndAngle(1.2, 1), out _, out var unneeded);
        await Assert.That(admitted).IsTrue();
        await Assert.That(unneeded).IsNull();
        var wrongFace = body.TryPrepareChamfer(edge, new(0), ChamferSize.FromDistanceAndAngle(1.2, 2.2), out _, out var unsupported);
        await Assert.That(wrongFace).IsFalse();
        await Assert.That(unsupported).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(before);
    }

    [Test]
    [Arguments("box", "box-setbacks")]
    [Arguments("box", "box-chord")]
    [Arguments("box", "box-angle-too-large")]
    [Arguments("cylinder", "cylinder-plane-angle")]
    [Arguments("cylinder", "cylinder-wall-angle")]
    [Arguments("tilted", "tilted-unfold")]
    public async Task Should_resolve_dimensions_in_the_named_support_order_like_the_native_executive(string shape, string name)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{shape}-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var size = name switch
        {
            "box-setbacks" or "tilted-unfold" => ChamferSize.FromSetbacks(1, 2),
            "box-chord" => ChamferSize.FromChord(2),
            "box-angle-too-large" => ChamferSize.FromDistanceAndAngle(1.2, 2.2),
            _ => ChamferSize.FromDistanceAndAngle(1.2, 1),
        };
        foreach (var (index, expected) in native[$"{shape}-ridge"].Zip(native[name].Chunk(4)))
        {
            var edge = new BrepEdgeId((int)index);
            var first = new BrepFaceId((int)expected[0]);
            var fits = expected[1] == 1;
            var made = body.TryPrepareChamfer(edge, first, size, out var prepared);
            await Assert.That(made).IsEqualTo(fits);
            if (!fits)
            {
                await Assert.That(body.TryCreateChamferSurface(edge, first, size, out var refused)).IsFalse();
                await Assert.That(refused).IsNull();
                continue;
            }

            await Assert.That(prepared.FirstSupport).IsEqualTo(first);
            await Assert.That(prepared.SecondSupport).IsNotEqualTo(first);
            await Assert.That(prepared.FirstNormalOffset).IsEqualTo(expected[2]).Within(shape == "tilted" ? 3e-4 : 1e-8)
                .Because($"edge: {edge.Index}, wedge: {prepared.Definition?.WedgeAngleRadians}, tolerance: {body.GetEdge(edge).Tolerance}");
            await Assert.That(prepared.SecondNormalOffset).IsEqualTo(expected[3]).Within(shape == "tilted" ? 3e-4 : 1e-8);
            if (!native.TryGetValue($"{name}-points", out var points))
                continue;

            await Assert.That(body.TryCreateChamferSurface(edge, first, size, out var surface, 1e-7)).IsTrue();
            await Assert.That(surface!.Sizes).IsEqualTo(prepared.Definition!);
            var midpoint = surface.Domain.U.Midpoint;
            var a = surface.Evaluate(midpoint, 0);
            var b = surface.Evaluate(midpoint, 1);
            var firstFace = body.GetFace(first);
            var secondFace = body.GetFace(prepared.SecondSupport);
            await Assert.That(new SurfaceProjector(firstFace.Surface).TryProject(a, out _, 1e-7)).IsTrue();
            await Assert.That(new SurfaceProjector(secondFace.Surface).TryProject(b, out _, 1e-7)).IsTrue();
            var sectionStart = ReadSection(a);
            var sectionEnd = ReadSection(b);
            var chord = sectionEnd.OffsetFrom(sectionStart);
            foreach (var sample in points.Chunk(3))
            {
                var p = ReadSection(new(sample[0], sample[1], sample[2]));
                var t = Math.Clamp(p.OffsetFrom(sectionStart).Dot(chord) / chord.LengthSquared, 0, 1);
                await Assert.That(p.OffsetFrom(sectionStart.Along(chord, t)).Length).IsLessThan(2e-6);
            }
            if (shape == "box")
            {
                await Assert.That(surface.TryCreateStraightSplineForm(1e-7, out var form)).IsTrue();
                var sheet = BrepPrimitives.CreateRectangularSplineSheet(form!.NurbsForm, null)
                    .WithProceduralBlend(new(0), surface, 1e-7);
                var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecord(sheet)))!;
                var loaded = BrepConverter.ToKernel(record, validateTopology: true);
                var loadedChamfer = (ChamferSurface3d)loaded.GetFace(new(0)).ProceduralBlend!.Definition;
                await Assert.That(loadedChamfer.Sizes).IsEqualTo(surface.Sizes);
                await Assert.That(loadedChamfer.Evaluate(midpoint, .4).OffsetFrom(surface.Evaluate(midpoint, .4)).Length).IsLessThan(1e-8);
            }
        }

        Point3d ReadSection(Point3d point) => shape == "box" ? new(0, point.Y, point.Z)
            : new(0, Math.Sqrt(point.X * point.X + point.Y * point.Y), point.Z);
    }
}
