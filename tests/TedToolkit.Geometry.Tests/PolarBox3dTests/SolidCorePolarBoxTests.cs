namespace TedToolkit.Geometry.Tests.PolarBox3dTests;

internal sealed class SolidCorePolarBoxTests
{
    private const double Tolerance = 8e-11;
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    public async Task Should_match_the_native_states_and_direction_bounds()
    {
        var native = await Native();
        var box = PolarBox3d.Empty;
        await Check(box, native["empty"]);
        foreach (var (name, direction) in new (string, Vector3d)[]
        {
            ("point", new(0, 0, 2)), ("arc", new(1, 0, 1)), ("region", new(0, 1, 1)), ("unbounded", new(0, 0, -1)),
        })
        {
            box = box.Include(direction);
            await Check(box, native[name]);
        }
    }

    [Test]
    public async Task Should_keep_seeded_and_unseeded_direction_arcs_after_the_basis_rotation()
    {
        var native = await Native();
        var lower = Azimuth(-.15);
        var upper = Azimuth(.25);
        var seeded = PolarBox3d.Empty.Include(X, Z).Include(upper).Include(lower);
        await Check(seeded, native["seeded-collapse"]);
        await Assert.That(seeded.EvaluateNormalized(0, 0).Subtract(lower).Length).IsLessThan(1e-12);
        await Assert.That(seeded.EvaluateNormalized(1, 1).Subtract(upper).Length).IsLessThan(1e-12);

        var unseeded = new PolarBox3d(X).Include(new(1, 0, 4e-7)).Include(Azimuth(.30)).Include(Azimuth(-.18));
        await Check(unseeded, native["unseeded-collapse"]);
        foreach (var direction in new[] { X, Azimuth(.30), Azimuth(-.18) })
        {
            await Assert.That(unseeded.TryProject(direction, out var uv)).IsTrue();
            await Assert.That(unseeded.AngleBounds.Contains(uv, 1e-12)).IsTrue();
        }
    }

    [Test]
    public async Task Should_transpose_and_negate_a_nonzero_thin_interval_before_reopening_the_region()
    {
        var native = await Native();
        var narrow = PolarBox3d.Empty.Include(X, Z).Include(FromAngles(2e-5, .35)).Include(FromAngles(1e-5, -.20))
            .Expand(-9.8e-6);
        await Check(narrow, native["thin-before"]);
        var middle = FromAngles(1e-5, .10);
        var collapsed = narrow.Include(middle);
        await Check(collapsed, native["thin-collapse"]);
        await Assert.That(collapsed.AngleBounds.U).IsEqualTo(narrow.AngleBounds.V);
        await Assert.That(collapsed.AngleBounds.V.Min).IsEqualTo(-narrow.AngleBounds.U.Max);
        await Assert.That(collapsed.AngleBounds.V.Max).IsEqualTo(-narrow.AngleBounds.U.Min);
        await Assert.That(collapsed.TryProject(middle, out var projected)).IsTrue();
        await Assert.That(projected.OffsetFrom(new(native["thin-middle"][0], native["thin-middle"][1])).Length)
            .IsLessThan(Tolerance);

        await Assert.That(collapsed.TryGetBasis(out var pole, out var first, out var second)).IsTrue();
        var added = pole.Scale(Math.Cos(.10)).Subtract(second.Scale(Math.Sin(.10)))
            .Add(first.Scale(Math.Tan(.12) * Math.Cos(.10)));
        var reopened = collapsed.Include(added);
        await Check(reopened, native["thin-reopened"]);
        foreach (var direction in new[] { middle, added })
        {
            await Assert.That(reopened.TryProject(direction, out var uv)).IsTrue();
            await Assert.That(reopened.AngleBounds.Contains(uv, Tolerance)).IsTrue();
        }

        var inset = reopened.Expand(-5);
        var inverted = native["region-over-inset"];
        await Assert.That(inset.Kind).IsEqualTo((PolarBoxKind)inverted[0]);
        await Assert.That(inset.AngleBounds.HasNegativeArea).IsTrue();
        await Assert.That(inset.AngleBounds.Min.OffsetFrom(new(inverted[1], inverted[2])).Length).IsLessThan(Tolerance);
        await Assert.That(inset.AngleBounds.Max.OffsetFrom(new(inverted[3], inverted[4])).Length).IsLessThan(Tolerance);
    }

    [Test]
    public async Task Should_retain_an_arc_when_the_inset_would_reverse_its_interval()
    {
        var native = await Native();
        var arc = new PolarBox3d(X).Include(new(1, 0, .5));
        await Assert.That(arc.Expand(-1)).IsEqualTo(arc);
        await Check(arc.Expand(-1), native["arc-over-inset"]);
        await Assert.That(() => arc.Expand(double.NaN)).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task Check(PolarBox3d box, double[] row)
    {
        await Assert.That(box.Kind).IsEqualTo((PolarBoxKind)row[0]);
        await Assert.That(box.SolidAngle).IsEqualTo(row[1]).Within(Tolerance);
        if (row.Length == 2)
            return;
        await Assert.That(box.AngleBounds.Min.OffsetFrom(new(row[2], row[3])).Length).IsLessThan(Tolerance);
        await Assert.That(box.AngleBounds.Max.OffsetFrom(new(row[4], row[5])).Length).IsLessThan(Tolerance);
        var count = (int)row[6];
        await Assert.That(box.BoundaryDirectionCount).IsEqualTo(count);
        await Assert.That(box.TryGetBasis(out var pole, out var first, out var second)).IsTrue();
        await Assert.That(pole.Subtract(VectorAt(7)).Length).IsLessThan(Tolerance);
        if (box.Kind is not (PolarBoxKind.Point or PolarBoxKind.PointWithBasis))
        {
            await Assert.That(first.Subtract(VectorAt(10)).Length).IsLessThan(Tolerance);
            await Assert.That(second.Subtract(VectorAt(13)).Length).IsLessThan(Tolerance);
        }

        var boundary = new Vector3d[count];
        box.CopyBoundaryDirections(boundary);
        for (var i = 0; i < boundary.Length; i++)
            await Assert.That(boundary[i].Subtract(VectorAt(16 + 3 * i)).Length).IsLessThan(Tolerance);

        Vector3d VectorAt(int index) => new(row[index], row[index + 1], row[index + 2]);
    }

    private static Vector3d Azimuth(double angle) => new(Math.Cos(angle), Math.Sin(angle), 0);

    private static Vector3d FromAngles(double u, double v) => new(Math.Cos(u), Math.Tan(v) * Math.Cos(u), -Math.Sin(u));

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("polar_box_transitions", "TEDTOOLKIT_POLAR_BOX_TRANSITIONS_REFERENCE");
}
