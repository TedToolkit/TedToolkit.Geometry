namespace TedToolkit.Geometry.Tests;

internal sealed class BrepBooleanMaterialRetentionTests
{
    [Test]
    public async Task Should_find_the_material_side_of_each_retained_use_in_a_union()
    {
        var first = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var second = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(8, 0, 0)), 1, 1, 1);
        var body = Brep.Boolean(first, second, BrepBooleanOperation.Union);
        var exterior = body.Shells.ToArray().Where(shell => body.GetRegion(shell.Region).IsExterior)
            .SelectMany(shell => shell.Faces.ToArray()).ToArray();
        var wrongSide = exterior[0] with { IsReversed = !exterior[0].IsReversed };

        await Assert.That(Brep.RetainsUnionMaterial(body, exterior)).IsTrue();
        await Assert.That(Brep.RetainsUnionMaterial(body, [wrongSide, .. exterior.AsSpan(1).ToArray()])).IsFalse();
    }

    [Test]
    public async Task Should_require_a_material_region_when_no_face_use_survives()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var empty = Brep.Boolean(body, body, BrepBooleanOperation.Difference);

        await Assert.That(Brep.RetainsUnionMaterial(body, [])).IsTrue();
        await Assert.That(Brep.RetainsUnionMaterial(empty, [])).IsFalse();
    }

    [Test]
    public async Task Should_keep_the_material_of_the_joined_bar_in_the_native_regression()
    {
        var expected = (await SolidCoreReference.ReadObservations("coincident_line_preclassification",
            "TEDTOOLKIT_COINCIDENT_LINE_PRECLASSIFICATION_REFERENCE"))["wr619-ordinary"];
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 4, 4);
        var bar = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(2, 1, 1)), 4, 2, 2);

        var result = Brep.Boolean(box, bar, BrepBooleanOperation.Union);

        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.Regions.ToArray().Count(region => !region.IsVoid)).IsEqualTo((int)expected[0]);
        await Assert.That(result.Faces.Length).IsEqualTo((int)expected[1]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)expected[2]);
        await Assert.That(result.GetVolume()).IsEqualTo(expected[3]).Within(1e-10);
    }

    [Test]
    [Arguments("pocket", .5, 3.5, 1, 2)]
    [Arguments("notch", 2, 5, 2.5, 1)]
    public async Task Should_refuse_the_native_pocketed_regressions(string name, double low, double high, double z, double height)
    {
        const double zone = 1e-5;
        const double gap = 5e-6;
        var native = await SolidCoreReference.ReadObservations("coincident_line_preclassification",
            "TEDTOOLKIT_COINCIDENT_LINE_PRECLASSIFICATION_REFERENCE");
        var left = Brep.Boolean(Box(Frame3d.Identity.Translate(new(-2, 16, 0)), 12, 4, 4),
            Box(Frame3d.Identity.Translate(new(2, 19, low)), 1, 2, high - low), BrepBooleanOperation.Difference, zone);
        var angle = Math.Atan(.1);
        var half = gap / .1;
        await Assert.That(Frame3d.TryCreate(new((2 - half) - half, 20 - gap, z), new(Math.Cos(angle), Math.Sin(angle), 0),
            new(-Math.Sin(angle), Math.Cos(angle), 0), out var frame)).IsTrue();
        var right = Box(frame, 4, 4, height);
        var separate = Box(Frame3d.Identity.Translate(new(40, 40, 0)), 2, 2, 2);

        foreach (var remote in new[] { "none", "first", "second" })
        {
            var first = remote == "first" ? Brep.Boolean(left, separate, BrepBooleanOperation.Union, zone) : left;
            var second = remote == "second" ? Brep.Boolean(right, separate, BrepBooleanOperation.Union, zone) : right;
            Action union = () => Brep.Boolean(first, second, BrepBooleanOperation.Union, zone);

            await Assert.That(native[$"wr619-{name}-{remote}"][0]).IsEqualTo(1);
            await Assert.That(union).Throws<InvalidOperationException>();
        }

        static Brep Box(Frame3d frame, double x, double y, double z)
        {
            var body = BrepPrimitives.CreateBox(frame, x, y, z);
            return new(body.Vertices.ToArray().Select(vertex => vertex with { Tolerance = zone }).ToArray(),
                body.Edges.ToArray().Select(edge => edge with { Tolerance = zone }).ToArray(),
                body.Loops.ToArray(), body.Faces.ToArray(), body.Shells.ToArray(), body.Regions.ToArray(), zone);
        }
    }
}
