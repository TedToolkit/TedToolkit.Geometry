using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class FaceLabelTests
{
    /// <summary>Ports SolidCore's limiting cone and torus labels that require a separate NURBS form.</summary>
    [Test]
    public async Task Should_accept_limiting_face_labels_with_their_spline_form()
    {
        var rust = await SolidCoreReference.ReadObservations("face_labels", "TEDTOOLKIT_FACE_LABELS_SOLIDCORE_REFERENCE");
        var frame = new FrameRecord(new(1, 2, 3), new(1, 0, 0), new(0, 1, 0));
        (string Name, SurfaceRecord Label, Type KernelType)[] labels =
        [
            ("limiting-cone", new ConeSurfaceRecord(frame, 2, 1e-13), typeof(ConeFaceLabel)),
            ("zero-angle-cone", new ConeSurfaceRecord(frame, 2, 0), typeof(ConeFaceLabel)),
            ("spindle-torus", new TorusSurfaceRecord(frame, 1, 2, 0), typeof(TorusFaceLabel)),
            ("horn-torus", new TorusSurfaceRecord(frame, 2, 2, 0), typeof(TorusFaceLabel)),
        ];

        foreach (var item in labels)
        {
            var record = Sheet(item.Label, domain: null);
            record.ValidateStructure();
            await Assert.That(rust[item.Name][0]).IsEqualTo(1);

            var faceRecord = record.Faces[0] with { ModeledDomain = new(0, 0, 1, 1) };
            record = record with { Faces = [faceRecord] };
            var body = await RoundTrip(record);
            await Assert.That(rust[item.Name][1]).IsEqualTo(1);
            await Assert.That(body.GetFace(new(0)).SurfaceLabel!.GetType()).IsEqualTo(item.KernelType);
            await AssertModeledPatch(body);

            var bare = record with { Faces = [faceRecord with { Surface = null }] };
            Func<Brep> withoutSpline = () => BrepConverter.ToKernel(bare);
            await Assert.That(withoutSpline).Throws<ArgumentException>();
            await Assert.That(rust[item.Name][2]).IsEqualTo(0);
            Func<ISurface3d> standalone = () => SurfaceConverter.ToKernel(item.Label);
            await Assert.That(standalone).Throws<ArgumentOutOfRangeException>();
        }
    }

    /// <summary>Preserves spherical, ball-patch, and revolution labels through face operations and record exchange.</summary>
    [Test]
    public async Task Should_keep_the_label_and_chart_through_copy_and_spatial_mapping()
    {
        var frame = new FrameRecord(new(1, 2, 3), new(1, 0, 0), new(0, 1, 0));
        var sphere = new SphereSurfaceRecord(frame, 2);
        var revolution = new PlacedRevolutionSurfaceRecord(new SegmentRecord(new(1, 0, 0), new(1, 0, 2)),
            default, new(0, 0, 1), [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], true);
        FaceDomainRecord domain = new(0, 0, 1, 1);

        var spherical = await RoundTrip(Sheet(sphere, domain));
        await Assert.That(BrepPrimitives.TryCreateBallCorner(new(1, 2, 3), 2,
            [new(0, 0, 1), new(1, 0, 0), new(0, 1, 0)], out var corner)).IsTrue();
        var patch = await RoundTrip(BrepConverter.ToRecord(corner!));
        var revolved = await RoundTrip(Sheet(revolution, domain));
        var withMass = spherical.WithFaceMassAttribute(new(0), new(2, .25));
        await Assert.That(BrepConverter.ToRecord(withMass).Faces[0].SurfaceLabel).IsEqualTo(sphere);
        await Assert.That(BrepConverter.ToRecord(withMass).Faces[0].ModeledDomain).IsEqualTo(domain);

        var moved = patch.Scale(new(2, 2, 2)).Translate(new(1, 0, 0));
        await Assert.That(moved.GetFace(new(0)).SurfaceLabel is BallPatchLabel).IsTrue();
        await Assert.That(BrepConverter.ToRecord(moved).Faces[0].SurfaceLabel)
            .IsEqualTo(new BallPatchSurfaceRecord(new(3, 4, 6), 4));
        await Assert.That(moved.GetFace(new(0)).Surface.DomainU).IsEqualTo((0d, 1d));
        await Assert.That(moved.GetFaceArea(new(0))).IsEqualTo(8 * Math.PI).Within(1e-6);

        var distorted = spherical.Scale(new(2, 1, 1));
        await Assert.That(distorted.GetFace(new(0)).SurfaceLabel).IsNull();
        await GeometryAssert.Close(distorted.GetFaceArea(new(0)), 2, "affine spline support area");
        var movedRevolution = revolved.Scale(new(2, 1, 1)).Translate(new(3, 1, 4));
        var source = ((RevolutionFaceLabel)revolved.GetFace(new(0)).SurfaceLabel!).Revolution;
        var mapped = ((RevolutionFaceLabel)movedRevolution.GetFace(new(0)).SurfaceLabel!).Revolution;
        var point = source.Evaluate(.5, 0);
        await Assert.That(mapped.Evaluate(.5, 0)).IsEqualTo(new Point3d(2 * point.X + 3, point.Y + 1, point.Z + 4));
    }

    /// <summary>Measures the modeled rectangle of an untrimmed face and rejects parameter ranges outside its spline.</summary>
    [Test]
    public async Task Should_use_the_modeled_rectangle_for_untrimmed_operations()
    {
        var record = Sheet(new BallPatchSurfaceRecord(default, 2), new(0, 0, 1, 1));
        var face = record.Faces[0] with { Loops = [] };
        var untrimmed = record with { Faces = [face] };
        await Assert.That(BrepConverter.ToKernel(untrimmed).GetFace(new(0)).SurfaceLabel).IsNull();
        await GeometryAssert.Close(BrepOperations.Measure(untrimmed).SurfaceArea, 1, "modeled rectangle area");
        var invalid = untrimmed with { Faces = [face with { ModeledDomain = new(-11, 0, 1, 1) }] };
        Func<Brep> importOutsideRange = () => BrepConverter.ToKernel(invalid);
        await Assert.That(importOutsideRange).Throws<ArgumentException>();
    }

    /// <summary>Preserves the analytic labels of primitives along with their full NURBS form and topology.</summary>
    [Test]
    public async Task Should_export_labels_from_analytic_primitives()
    {
        var frame = Frame3d.Identity.Translate(new(1, 2, 3));
        var stored = FrameConverter.ToRecord(frame);
        (Brep Body, SurfaceRecord Label)[] cases =
        [
            (BrepPrimitives.CreateCylinder(frame, 2, 3), new CylinderSurfaceRecord(stored, 2)),
            (BrepPrimitives.CreateCone(frame, 2, 1, 3), new ConeSurfaceRecord(stored, 2, Math.Atan2(-1, 3))),
            (BrepPrimitives.CreateSphere(frame, 2), new SphereSurfaceRecord(stored, 2)),
            (BrepPrimitives.CreateTorus(frame, 5, 1), new TorusSurfaceRecord(stored, 5, 1, 0)),
        ];
        foreach (var item in cases)
        {
            var record = BrepConverter.ToRecord(item.Body);
            await Assert.That(record.Faces[0].SurfaceLabel).IsEqualTo(item.Label);
            await Assert.That((await RoundTrip(record)).IsManifoldSolid).IsTrue();
        }
    }

    private static BrepRecord Sheet(SurfaceRecord label, FaceDomainRecord? domain)
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        var support = new SplineSurfaceRecord(1, 1,
            [new(-10, -10, 0), new(-10, 10, 0), new(10, -10, 0), new(10, 10, 0)],
            [-10, -10, 10, 10], [-10, -10, 10, 10], []);
        return source with { Faces = [source.Faces[0] with { Surface = support, SurfaceLabel = label, ModeledDomain = domain }] };
    }

    private static async Task<Brep> RoundTrip(BrepRecord record)
    {
        var serialized = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(serialized)!);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(serialized);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body.Copy()))).IsEqualTo(serialized);
        return body;
    }

    private static async Task AssertModeledPatch(Brep body)
    {
        var face = body.GetFace(new(0));
        await Assert.That(face.NurbsForm.DomainU).IsEqualTo((-10d, 10d));
        await Assert.That(face.Surface.DomainU).IsEqualTo((0d, 1d));
        await Assert.That(face.Surface.DomainV).IsEqualTo((0d, 1d));
        var point = face.Surface.Evaluate(.25, .5);
        await GeometryAssert.Close(point.X, .25, "UV U on the modeled patch");
        await GeometryAssert.Close(point.Y, .5, "UV V on the modeled patch");
        await GeometryAssert.Close(body.GetFaceArea(new(0)), 1, "modeled sheet area");
    }
}
