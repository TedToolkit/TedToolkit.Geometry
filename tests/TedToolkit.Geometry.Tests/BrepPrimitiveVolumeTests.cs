using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepPrimitiveVolumeTests
{
    /// <summary>Matches the pinned primitive proof across the native sizes, aspect ratios and translations.</summary>
    [Test]
    [Arguments("box", "box", 1d, 2d, 3d, 2d, 3d, 4d)]
    [Arguments("box-origin", "box", 0d, 0d, 0d, 1d, 1d, 1d)]
    [Arguments("box-slender", "box", -5.5, .1, 7.3, .3, 12d, .7)]
    [Arguments("box-tiny", "box", 0d, 0d, 0d, .001, .001, .001)]
    [Arguments("box-distant", "box", 1e3, -2e3, 5e2, 10d, 20d, 30d)]
    [Arguments("cylinder", "cylinder", 1d, 2d, 3d, 3d, 10d, 0d)]
    [Arguments("cylinder-origin", "cylinder", 0d, 0d, 0d, 5d, 10d, 0d)]
    [Arguments("cylinder-slender", "cylinder", -4d, 7.5, .25, .4, 12d, 0d)]
    [Arguments("cylinder-tiny", "cylinder", 0d, 0d, 0d, .001, .001, 0d)]
    [Arguments("sphere", "sphere", 1d, 2d, 3d, 5d, 0d, 0d)]
    [Arguments("sphere-origin", "sphere", 0d, 0d, 0d, .75, 0d, 0d)]
    [Arguments("torus", "torus", 1d, 2d, 3d, 10d, 3d, 0d)]
    [Arguments("torus-near-horn", "torus", 0d, 0d, 0d, 2d, 1.5, 0d)]
    public async Task Should_certify_the_native_primitive_cases(string sample, string type, double x, double y, double z,
        double first, double second, double third)
    {
        var reference = (await Read())[sample];
        var frame = Frame3d.Identity.Translate(new(x, y, z));
        var template = Template(type, frame, first, second, third);
        var (body, exact) = Build(template);

        await Assert.That(body.TryCertifyOutwardPrimitive(template, out var bound)).IsEqualTo(reference[0] == 1);
        await Assert.That(bound.Sign).IsEqualTo(reference[1] == 1 ? BrepVolumeSign.Positive : BrepVolumeSign.Undecided);
        await CheckVolume(bound, exact);
        await Assert.That(body.TryGetVolumeEnclosure(out var selected)).IsTrue();
        await CheckVolume(selected, exact);
    }

    /// <summary>Checks an authored template hint against the actual geometry and refuses incorrect dimensions.</summary>
    [Test]
    [Arguments("near-box")]
    [Arguments("near-cylinder")]
    [Arguments("wrong-origin")]
    [Arguments("wrong-kind")]
    [Arguments("zero-width")]
    [Arguments("nonfinite-width")]
    [Arguments("horn")]
    [Arguments("wrong-radius")]
    [Arguments("negative-radius")]
    public async Task Should_bound_small_discrepancies_and_refuse_wrong_templates(string key)
    {
        var reference = (await Read())[key];
        var frame = Frame3d.Identity;
        var unit = key is "near-cylinder" or "wrong-radius" or "negative-radius"
            ? (BrepPrimitiveTemplate)new BrepPrimitiveTemplate.Cylinder(frame, 1, 1)
            : new BrepPrimitiveTemplate.Box(frame, 1, 1, 1);
        var (body, exact) = Build(unit);
        BrepPrimitiveTemplate hint = key switch
        {
            "near-box" => new BrepPrimitiveTemplate.Box(frame.Translate(new(1e-8, 0, 0)), 1, 1, 1),
            "near-cylinder" => new BrepPrimitiveTemplate.Cylinder(frame.Translate(new(1e-9, 0, 0)), 1, 1),
            "wrong-origin" => new BrepPrimitiveTemplate.Box(frame.Translate(new(500, 0, 0)), 1, 1, 1),
            "wrong-kind" => new BrepPrimitiveTemplate.Sphere(frame, 1),
            "zero-width" => new BrepPrimitiveTemplate.Box(frame, 0, 1, 1),
            "nonfinite-width" => new BrepPrimitiveTemplate.Box(frame, double.NaN, 1, 1),
            "horn" => new BrepPrimitiveTemplate.Torus(frame, 1, 1),
            "wrong-radius" => new BrepPrimitiveTemplate.Cylinder(frame, 300, 1),
            _ => new BrepPrimitiveTemplate.Cylinder(frame, -1, 1),
        };

        var certified = body.TryCertifyOutwardPrimitive(hint, out var volume);
        await Assert.That(certified).IsEqualTo(reference[0] == 1);
        if (certified)
        {
            await CheckVolume(volume, exact);
            await Assert.That(volume.GapAllowance).IsGreaterThan(0);
        }
    }

    /// <summary>Preserves certified signed-volume bounds through rotation and portable record conversion.</summary>
    [Test]
    [Arguments("box", 2d, 3d, 4d)]
    [Arguments("cylinder", 2d, 5d, 0d)]
    [Arguments("sphere", 2d, 0d, 0d)]
    [Arguments("torus", 5d, 1d, 0d)]
    public async Task Should_certify_the_same_layout_after_placement_and_record_round_trip(string type,
        double first, double second, double third)
    {
        var frame = Frame3d.FromEulerAngles(.25, .42, -.6, new(30, -20, 15));
        var template = Template(type, frame, first, second, third);
        var (body, exact) = Build(template);
        var restored = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(body));
        await Assert.That(restored.TryCertifyOutwardPrimitive(template, out var enclosure)).IsTrue();
        await CheckVolume(enclosure, exact);
        await Assert.That(restored.TryGetVolumeEnclosure(out var automatic)).IsTrue();
        await CheckVolume(automatic, exact);
    }

    /// <summary>Revalidates the wall and material orientation instead of trusting the primitive label.</summary>
    [Test]
    public async Task Should_refuse_a_large_net_deformation_or_reversed_material_side()
    {
        var template = new BrepPrimitiveTemplate.Cylinder(Frame3d.Identity, 3, 10);
        var (body, exact) = Build(template);
        var near = WithMovedWallControl(body, 1e-9);
        await Assert.That(near.TryCertifyOutwardPrimitive(template, out var perturbation)).IsTrue();
        await CheckVolume(perturbation, exact);

        var far = WithMovedWallControl(body, 30);
        await Assert.That(far.TryCertifyOutwardPrimitive(template, out _)).IsFalse();
        await Assert.That(far.TryGetVolumeEnclosure(out var generalEnclosure)).IsTrue();
        await Assert.That(generalEnclosure.GapAllowance).IsGreaterThan(0);
        await Assert.That(far.CheckSoundness().Validation.IsValid).IsFalse();
        var shells = body.Shells.ToArray().Select(shell => new BrepShell(shell.Region,
            shell.Faces.ToArray().Select(face => face with { IsReversed = !face.IsReversed }).ToArray())).ToArray();
        var inward = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(),
            body.Faces.ToArray(), shells, body.Regions.ToArray());
        await Assert.That(inward.TryCertifyOutwardPrimitive(template, out _)).IsFalse();
        await Assert.That(body.RemoveFaces([new(1)]).TryCertifyOutwardPrimitive(template, out _)).IsFalse();
        await Assert.That(() => body.TryCertifyOutwardPrimitive(template, out _, new(canceled: true))).Throws<OperationCanceledException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Read() =>
        SolidCoreReference.ReadObservations("primitive_outward", "TEDTOOLKIT_PRIMITIVE_OUTWARD_REFERENCE");

    private static BrepPrimitiveTemplate Template(string type, Frame3d frame, double first, double second, double third) => type switch
    {
        "box" => new BrepPrimitiveTemplate.Box(frame, first, second, third),
        "cylinder" => new BrepPrimitiveTemplate.Cylinder(frame, first, second),
        "sphere" => new BrepPrimitiveTemplate.Sphere(frame, first),
        "torus" => new BrepPrimitiveTemplate.Torus(frame, first, second),
        _ => throw new ArgumentOutOfRangeException(nameof(type)),
    };

    private static (Brep Body, double Volume) Build(BrepPrimitiveTemplate template) => template switch
    {
        BrepPrimitiveTemplate.Box t => (BrepPrimitives.CreateBox(t.Frame, t.Length, t.Width, t.Height), t.Length * t.Width * t.Height),
        BrepPrimitiveTemplate.Cylinder t => (BrepPrimitives.CreateCylinder(t.Frame, t.Radius, t.Height), Math.PI * t.Radius * t.Radius * t.Height),
        BrepPrimitiveTemplate.Sphere t => (BrepPrimitives.CreateSphere(t.Frame, t.Radius), 4 * Math.PI * t.Radius * t.Radius * t.Radius / 3),
        BrepPrimitiveTemplate.Torus t => (BrepPrimitives.CreateTorus(t.Frame, t.MajorRadius, t.MinorRadius),
            2 * Math.PI * Math.PI * t.MajorRadius * t.MinorRadius * t.MinorRadius),
        _ => throw new ArgumentOutOfRangeException(nameof(template)),
    };

    private static async Task CheckVolume(BrepVolumeEnclosure enclosure, double exact)
    {
        await Assert.That(enclosure.Sign).IsEqualTo(BrepVolumeSign.Positive);
        await Assert.That(enclosure.Lower).IsLessThanOrEqualTo(exact);
        await Assert.That(enclosure.Upper).IsGreaterThanOrEqualTo(exact);
    }

    private static Brep WithMovedWallControl(Brep source, double distance)
    {
        var faces = source.Faces.ToArray();
        var face = faces[0];
        var wall = face.Surface;
        var points = wall.ControlPoints.ToArray();
        points[2] = points[2] with { X = points[2].X + distance };
        var changed = new BSplineSurface(wall.DegreeU, wall.DegreeV, points, wall.KnotsU, wall.KnotsV, wall.Weights);
        faces[0] = new(changed, face.Loops.ToArray(), face.FirstSideIsReversed, surfaceLabel: face.SurfaceLabel);
        return new(source.Vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(), faces,
            source.Shells.ToArray(), source.Regions.ToArray());
    }
}
