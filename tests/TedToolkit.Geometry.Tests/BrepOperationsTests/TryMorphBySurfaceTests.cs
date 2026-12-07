using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryMorphBySurfaceTests
{
    private static readonly BrepFaceId Top = new(1);

    /// <summary>Uses each actual trim rectangle and the reversed control face's logical normal.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_morph_the_whole_box_between_selected_cropped_faces(bool swapUv)
    {
        var body = InteriorBox();
        var basis = PlanarReference(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 1), new(-2, -3, 14, 15));
        var reflected = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 5, 1).Scale(new(-1, 1, 1)).Translate(new(27, 11, 4));
        var control = PlanarReference(reflected, new(-3, -4, 25, 14));
        await Assert.That(basis.Faces[Top.Index].FirstSideIsReversed).IsFalse();
        await Assert.That(control.Faces[Top.Index].FirstSideIsReversed).IsTrue();
        var options = swapUv ? new SurfaceMorphOptions(SwapUV: true, BaseForward: false, TargetForward: false, Tolerance: .01) : null;

        await Assert.That(BrepOperations.TryMorphBySurface(body, basis, Top, control, Top, out var result, options)).IsTrue();

        var record = result!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Vertices.Length).IsEqualTo(body.Vertices.Length);
        for (var i = 0; i < body.Vertices.Length; i++)
        {
            var before = body.Vertices[i].Point;
            var (u, v) = swapUv ? (before.Y, before.X) : (before.X, before.Y);
            await Assert.That(record.Vertices[i].Point.X).IsEqualTo(27 - 2 * u).Within(1e-10);
            await Assert.That(record.Vertices[i].Point.Y).IsEqualTo(11 + v / 2).Within(1e-10);
            await Assert.That(record.Vertices[i].Point.Z).IsEqualTo(before.Z + 4).Within(1e-10);
        }

        var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(rebuilt.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(rebuilt.GetVolume()).IsEqualTo(6).Within(1e-8);
    }

    /// <summary>Refits the portable target using the authored spline chart on the selected control face.</summary>
    [Test]
    public async Task Should_refit_a_box_against_a_quadratic_control_face()
    {
        const double scale = .15;
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, .24, .30, .37).Translate(new(.22, .26, .1));
        var body = BrepConverter.ToRecord(source);
        var basis = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1));
        var control = QuadraticControl();
        var options = new SurfaceMorphOptions(OffsetMode: SurfaceMorphOffsetMode.Translate, Scale: scale, Tolerance: .002);

        await Assert.That(BrepOperations.TryMorphBySurface(body, basis, Top, control, new(0), out var result, options)).IsTrue();

        var record = result!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(rebuilt.IsManifoldSolid).IsTrue();
        await Assert.That(rebuilt.GetVolume()).IsEqualTo(.24 * .30 * .37).Within(.00015);
        for (var i = 0; i < body.Vertices.Length; i++)
        {
            var before = body.Vertices[i].Point;
            // Translate mode retains the input offset from the base plane at z = 1.
            await Assert.That(record.Vertices[i].Point.Z).IsEqualTo(before.Z + scale * (before.X * before.X - 1)).Within(1e-9);
        }
    }

    /// <summary>Refuses a target spanning the clamp of the actual base trims even when the stored chart is wider.</summary>
    [Test]
    public async Task Should_refuse_when_projection_crosses_the_effective_base_domain()
    {
        var body = InteriorBox();
        var basis = PlanarReference(BrepPrimitives.CreateBox(Frame3d.Identity, 3, 10, 1), new(-2, -3, 14, 15));
        var control = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 1));

        await Assert.That(BrepOperations.TryMorphBySurface(body, basis, Top, control, Top, out var result)).IsFalse();
        await Assert.That(result).IsNull();
    }

    /// <summary>Preserves the cylinder's authored analytic geometry at zero scale after validating the map options.</summary>
    [Test]
    public async Task Should_keep_the_exact_cylinder_at_zero_scale()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(5, 5, 0)), 3, 4);
        var body = BrepConverter.ToRecord(cylinder);
        var basis = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 1));
        var control = QuadraticControl();
        await Assert.That(body.Faces.Any(face => face.SurfaceLabel is CylinderSurfaceRecord)).IsTrue();

        await Assert.That(BrepOperations.TryMorphBySurface(body, basis, Top, control, new(0), out var result,
            new(Scale: 0))).IsTrue();
        await Assert.That(ReferenceEquals(body, result)).IsTrue();
        await Assert.That(() => BrepOperations.TryMorphBySurface(body, basis, Top, control, new(0), out _,
            new(ProjectionDirection: new Vector3d(0, 0, 0), Scale: 0))).Throws<ArgumentException>();
    }

    /// <summary>Reports a face ID outside its own input record.</summary>
    [Test]
    [Arguments(true, -1)]
    [Arguments(false, 6)]
    public async Task Should_reject_an_invalid_reference_face_id(bool invalidBase, int index)
    {
        var body = InteriorBox();
        var invalid = new BrepFaceId(index);
        await Assert.That(() => BrepOperations.TryMorphBySurface(body, body, invalidBase ? invalid : Top,
            body, invalidBase ? Top : invalid, out _)).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Rejects any tolerance that is not finite and positive.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(-.01)]
    [Arguments(double.PositiveInfinity)]
    [Arguments(double.NaN)]
    public async Task Should_reject_an_invalid_morph_tolerance(double tolerance)
    {
        var body = InteriorBox();
        await Assert.That(() => BrepOperations.TryMorphBySurface(body, body, Top, body, Top, out _,
            new(Tolerance: tolerance))).Throws<ArgumentOutOfRangeException>();
    }

    private static BrepRecord InteriorBox() =>
        BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 1).Translate(new(2, 3, 2)));

    private static BrepRecord PlanarReference(Brep body, FaceDomainRecord supportDomain)
    {
        var record = BrepConverter.ToRecord(body);
        return record with { Faces = record.Faces.SetItem(Top.Index, record.Faces[Top.Index] with { ModeledDomain = supportDomain }) };
    }

    private static BrepRecord QuadraticControl()
    {
        var surface = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 1), new(1, 1, 1)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        return BrepConverter.ToRecord(BrepPrimitives.CreateSurfaceSheet(surface));
    }
}
