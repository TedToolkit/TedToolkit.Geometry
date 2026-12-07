using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class DraftFacesTests
{
    /// <summary>Compares closed drafted solids, exact volumes, and portable boundary reconstruction with SolidCore.</summary>
    [Test]
    [Arguments("front")]
    [Arguments("front-and-right")]
    [Arguments("oblique")]
    [Arguments("outward")]
    [Arguments("pin")]
    [Arguments("needle")]
    [Arguments("frustum")]
    [Arguments("bore")]
    [Arguments("both-walls")]
    public async Task Should_rebuild_the_closed_boundary_when_faces_are_drafted(string name)
    {
        var (input, row, faces, draft) = await Read(name);
        var index = 11 + faces.Length;
        await Assert.That(row[index]).IsEqualTo(0d);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        var beforeVolume = source.GetVolume(1e-8);
        var record = BrepOperations.DraftFaces(input, faces, SurfaceConverter.ToRecord(draft));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.Faces.Length).IsEqualTo((int)row[index + 1]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)row[index + 2]);
        await Assert.That(result.Vertices.Length).IsEqualTo((int)row[index + 3]);
        await Assert.That(result.CheckTopology()).IsEmpty();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await CompareRetainedDefinitions(result, name + "-definitions", (int)row[index + 6]);
        var geometry = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(geometry.IsValid).IsTrue().Because(string.Join(", ", geometry.Findings));
        var area = row[index + 4];
        var volume = row[index + 5];
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(Math.Max(2e-6, area * 1e-8));
        var measuredVolume = result.GetVolume(1e-8);
        await Assert.That(measuredVolume).IsEqualTo(volume).Within(Math.Max(2e-6, volume * 1e-8));
        await Assert.That(measuredVolume).IsEqualTo(ExpectedVolume(name, draft.AngleRadians)).Within(Math.Max(2e-6, volume * 1e-8));
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(beforeVolume);
        foreach (var id in faces)
        {
            await Assert.That(source.TryDraftSurface(id, draft, out var expected, out _)).IsTrue();
            if (expected!.Support is PlanarSurface3d plane)
                await Assert.That(result.GetFace(id).Plane!.Evaluate(.17, .43).OffsetFrom(plane.Evaluate(.17, .43)).Length).IsLessThan(1e-9);
            else
                await Assert.That(result.GetFace(id).Surface.ActiveSurfaceBounds).IsEqualTo(source.GetFace(id).Surface.ActiveSurfaceBounds);
        }
        if (name is "bore" or "both-walls" or "oblique")
        {
            var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02)));
            await Assert.That(mesh.OpenEdges).IsEqualTo(0);
            await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        }
    }

    /// <summary>Refuses an invalid pull or crossing axial walls while leaving the source boundary intact.</summary>
    [Test]
    [Arguments("top-refused")]
    [Arguments("crossed-walls")]
    public async Task Should_refuse_invalid_geometry_without_changing_the_source(string name)
    {
        var (input, row, faces, draft) = await Read(name);
        await Assert.That(row[11 + faces.Length]).IsGreaterThan(0);
        var body = BrepConverter.ToKernel(input);
        var volume = body.GetVolume(1e-8);
        if (name == "top-refused")
            await Assert.That(() => body.DraftFaces(faces, draft)).Throws<NotSupportedException>();
        else
            await Assert.That(() => body.DraftFaces(faces, draft)).Throws<InvalidOperationException>();
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(volume);
        await Assert.That(body.CheckTopology()).IsEmpty();
    }

    /// <summary>Validates the operation arguments and cancellation before editing supports.</summary>
    [Test]
    public async Task Should_validate_selection_angle_and_cancellation()
    {
        var (input, _, faces, draft) = await Read("front");
        var body = BrepConverter.ToKernel(input);
        await Assert.That(() => body.DraftFaces([], draft)).Throws<ArgumentException>();
        await Assert.That(() => body.DraftFaces([faces[0], faces[0]], draft)).Throws<ArgumentException>();
        await Assert.That(() => body.DraftFaces([new(100)], draft)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.DraftFaces(faces, new(draft.NeutralPlane, draft.PullDirection, 0))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.DraftFaces(faces, draft, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Retains the radial draft through a solid similarity and matches the native affine definition policy.</summary>
    [Test]
    [Arguments("pin")]
    [Arguments("bore")]
    public async Task Should_keep_the_native_draft_definition_when_the_body_moves(string name)
    {
        var (input, _, faces, draft) = await Read(name);
        var body = BrepConverter.ToKernel(input).DraftFaces(faces, draft);
        var affine = (await SolidCoreReference.ReadObservations("draft_solid", "TEDTOOLKIT_DRAFT_SOLID_REFERENCE"))[name + "-affine"];
        var spin = Transform3d.CreateAxisRotation(new(1, 2, 3), new(0, .6, .8), .7);
        var map = Transform3d.CreateUniformScale(default, 2).Then(spin);
        var moved = body.Transform(map);
        var json = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(moved));
        var reopened = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await CompareRetainedDefinitions(reopened, name + "-moved-definitions", faces.Length);
        await Assert.That(reopened.IsManifoldSolid).IsTrue();
        await Assert.That(reopened.GetVolume(1e-8)).IsEqualTo(8 * body.GetVolume(1e-8)).Within(1e-5);

        var wall = faces[0];
        var swapped = BrepStitcher.FlipFaces(body, [wall]);
        await CompareRetainedDefinitions(swapped, name + "-definitions", (int)affine[0]);
        var original = body.GetFace(wall).DraftedSurface!;
        var transposed = swapped.GetFace(wall).DraftedSurface!;
        var u = original.Form.ActiveSurfaceBounds.U.Evaluate(.31);
        var v = original.Form.ActiveSurfaceBounds.V.Evaluate(.71);
        await Assert.That(transposed.Evaluate(v, u).OffsetFrom(original.Evaluate(u, v)).Length).IsLessThan(1e-12);

        await Assert.That(affine[1]).IsEqualTo(1d);
        await Assert.That(affine[3]).IsEqualTo(1d);
        var stretched = body.Scale(new(1, 2, 1));
        var reflected = body.Transform(Transform3d.CreatePlaneReflection(default, new(1, 0, 0)));
        await Assert.That(stretched.Faces.ToArray().Count(face => face.DraftedSurface is not null)).IsEqualTo((int)affine[2]);
        await Assert.That(reflected.Faces.ToArray().Count(face => face.DraftedSurface is not null)).IsEqualTo((int)affine[4]);
        await Assert.That(stretched.IsManifoldSolid && reflected.IsManifoldSolid).IsTrue();
        var point = original.Evaluate(u, v);
        await Assert.That(stretched.GetFace(wall).Surface.Evaluate(u, v).OffsetFrom(point with { Y = 2 * point.Y }).Length).IsLessThan(1e-10);
    }

    /// <summary>Rejects a face definition changed independently of its stored wall geometry.</summary>
    [Test]
    public async Task Should_refuse_a_modified_draft_in_the_solid_record()
    {
        var (input, _, faces, draft) = await Read("pin");
        var record = BrepOperations.DraftFaces(input, faces, SurfaceConverter.ToRecord(draft));
        var id = faces[0].Index;
        var face = record.Faces[id];
        var definition = face.Draft!;
        var invalidFace = face with { Draft = definition with { Draft = definition.Draft with { AngleRadians = .2 } } };
        var invalid = record with { Faces = record.Faces.SetItem(id, invalidFace) };
        await Assert.That(() => BrepConverter.ToKernel(invalid)).Throws<ArgumentException>();

        var conflicting = record with { Faces = record.Faces.SetItem(id, face with { ProceduralBlend = new(null!, 0, default) }) };
        await Assert.That(() => BrepConverter.ToKernel(conflicting)).Throws<ArgumentException>();
        var unnormalized = face with { Draft = definition with { Draft = definition.Draft with { PullDirection = new(0, 0, 2) } } };
        await Assert.That(() => BrepConverter.ValidateRecord(record with { Faces = record.Faces.SetItem(id, unnormalized) }))
            .Throws<ArgumentException>();
    }

    /// <summary>Compares spherical rim closure, area, volume, and welded meshes for full and axially cut bores.</summary>
    [Test]
    [Arguments("full", "one")]
    [Arguments("full", "five")]
    [Arguments("half", "one")]
    [Arguments("half", "five")]
    public async Task Should_retrim_spherical_ends_when_the_bore_is_drafted(string shape, string degrees)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord("draft_spherical_bore", "TEDTOOLKIT_DRAFT_SPHERICAL_BORE_REFERENCE", shape + "-input");
        var row = observations[shape + "-" + degrees];
        var input = BrepConverter.FromSolidCoreRecord(raw);
        var id = new BrepFaceId((int)row[0]);
        var draft = new SurfaceDraft(new(default, new(0, 0, 1)), new(0, 0, 1), row[1]);
        var record = BrepOperations.DraftFaces(input, [id], SurfaceConverter.ToRecord(draft));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!, validateTopology: true);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.Faces.Length).IsEqualTo((int)row[5]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)row[6]);
        await Assert.That(result.Vertices.Length).IsEqualTo((int)row[7]);
        await Assert.That(result.CheckTopology()).IsEmpty();
        await Assert.That(result.GetFace(id).DraftedSurface).IsNotNull();

        var slope = Math.Tan(row[1]);
        var change = 4 * Math.PI / 3 * (Math.Pow(8 + 9 * slope * slope, 1.5) / Math.Pow(1 + slope * slope, 2) - Math.Pow(8, 1.5));
        var before = source.GetVolume(1e-7);
        var after = result.GetVolume(1e-7);
        await Assert.That(before).IsEqualTo(row[2]).Within(2e-5);
        await Assert.That(after).IsEqualTo(row[3]).Within(2e-5);
        await Assert.That(after - before).IsEqualTo(shape == "half" ? change / 2 : change).Within(2e-5);
        await Assert.That(result.GetSurfaceArea(1e-7)).IsEqualTo(row[4]).Within(2e-5);

        var wall = result.GetFace(id);
        var rims = 0;
        foreach (var use in result.GetLoop(wall.Loops[0]).Edges.ToArray())
        {
            if (!result.GetRadialEdgeUses(use.Edge).ToArray().Any(side => result.GetFace(side.Face).SurfaceLabel is SphereFaceLabel))
                continue;
            rims++;
            var edge = result.GetEdge(use.Edge);
            for (var sample = 0; sample <= 4; sample++)
            {
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(sample / 4d));
                await Assert.That(point.OffsetFrom(default).Length).IsEqualTo(3d).Within(1e-10);
                await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(1 + slope * point.Z).Within(1e-10);
            }
        }
        await Assert.That(rims).IsEqualTo(2);
        var geometry = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(geometry.IsValid).IsTrue().Because(string.Join(", ", geometry.Findings));
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(shape == "full" ? 0 : 2);
    }

    private static async Task CompareRetainedDefinitions(Brep body, string fixture, int expectedCount)
    {
        var (raw, _) = await SolidCoreReference.ReadRecord("draft_solid", "TEDTOOLKIT_DRAFT_SOLID_REFERENCE", fixture);
        await Assert.That(raw.GetArrayLength()).IsEqualTo(expectedCount);
        var retained = body.Faces.ToArray().Where(face => face.DraftedSurface is not null).ToArray();
        await Assert.That(retained.Length).IsEqualTo(expectedCount);
        foreach (var definition in raw.EnumerateArray())
        {
            var native = (DraftedFaceSurface)SurfaceConverter.ToKernel(SurfaceConverter.FromSolidCoreDraftRecord(definition));
            var face = retained.Single(candidate => candidate.DraftedSurface!.UsesOutwardNormal == native.UsesOutwardNormal);
            var actual = face.DraftedSurface!;
            await Assert.That(actual.Form).IsEqualTo(face.NurbsForm);
            await Assert.That(actual.Draft.AngleRadians).IsEqualTo(native.Draft.AngleRadians);
            await Assert.That(actual.Draft.NeutralPlane.Origin.OffsetFrom(native.Draft.NeutralPlane.Origin).Length).IsLessThan(1e-9);
            await Assert.That(actual.Draft.NeutralPlane.Normal.Subtract(native.Draft.NeutralPlane.Normal).Length).IsLessThan(1e-12);
            await Assert.That(actual.Draft.PullDirection.Subtract(native.Draft.PullDirection).Length).IsLessThan(1e-12);
            var cone = (ConeSurface3d)native.Support;
            var bounds = actual.Form.ActiveSurfaceBounds;
            for (var index = 0; index <= 4; index++)
            {
                var fraction = index / 4d;
                var point = actual.Evaluate(bounds.U.Evaluate(fraction), bounds.V.Evaluate(1 - fraction));
                var local = cone.Frame.ToLocal(point);
                var radius = Math.FusedMultiplyAdd(local.Z, Math.Tan(cone.HalfAngleRadians), cone.RadiusAtOrigin);
                await Assert.That(double.Hypot(local.X, local.Y)).IsEqualTo(radius).Within(1e-9);
            }
        }
    }

    private static async Task<(BrepRecord Body, double[] Row, BrepFaceId[] Faces, SurfaceDraft Draft)> Read(string name)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord("draft_solid", "TEDTOOLKIT_DRAFT_SOLID_REFERENCE", name + "-input");
        var row = observations[name];
        var neutral = new Plane3d(new(row[0], row[1], row[2]), new(row[3], row[4], row[5]));
        var faces = row.AsSpan(11, (int)row[10]).ToArray().Select(id => new BrepFaceId((int)id)).ToArray();
        return (BrepConverter.FromSolidCoreRecord(raw), row, faces, new(neutral, new(row[6], row[7], row[8]), row[9]));
    }

    private static double ExpectedVolume(string name, double angle)
    {
        var slope = Math.Tan(angle);
        var frustumSlope = Math.Tan(Math.Atan(-.2) - angle);
        return name switch
        {
            "front" => 24000 - 40 * 200 * slope,
            "front-and-right" => 24000 - 70 * 200 * slope + 8000d / 3 * slope * slope,
            "oblique" => 24000 - 10200 * Math.Tan(Math.Asin(Math.Sin(angle) / .8)),
            "outward" => 24000 - 4800 * slope,
            "pin" => Frustum(5, 5 - 10 * slope, 10),
            "needle" => Frustum(.5, .5 - 1000 * slope, 1000),
            "frustum" => Frustum(4.6 - 2 * frustumSlope, 4.6 + 8 * frustumSlope, 10),
            "bore" => Frustum(8, 8, 10) - Frustum(3, 3 + 10 * slope, 10),
            "both-walls" => Frustum(8, 8 - 10 * slope, 10) - Frustum(3, 3 + 10 * slope, 10),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };

        static double Frustum(double lower, double upper, double height) =>
            Math.PI * height / 3 * (lower * lower + lower * upper + upper * upper);
    }
}
