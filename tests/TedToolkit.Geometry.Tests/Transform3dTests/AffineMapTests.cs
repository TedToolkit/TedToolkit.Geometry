namespace TedToolkit.Geometry.Tests.Transform3dTests;

internal sealed class AffineMapTests
{
    /// <summary>Compares row-vector maps, composition, inverse, bulk point application and pivot displacement with SolidCore.</summary>
    [Test]
    public async Task Should_match_native_affine_maps_and_keep_the_maps_fixed_points()
    {
        var native = await CurvatureSampleReference.Read();
        var maps = native["affine-operations-maps"];
        var (turn, translation, scale, reflection, composed) = Maps();
        await Assert.That(composed.TryInvertRegularAffine(out var inverse)).IsTrue();
        var offset = 0;
        foreach (var map in new[] { turn, translation, scale, reflection, composed, inverse })
        {
            var matrix = new double[16];
            map.CopyRowVectorMatrixTo(matrix);
            await Compare(matrix, maps, offset);
            offset += matrix.Length;
        }
        Point3d[] original = [new(1, 2, 3), new(4, 5, 6), new(-2, -3, -4)];
        var moved = (Point3d[])original.Clone();
        composed.TransformPoints(moved);
        await Compare(moved.SelectMany(Components).ToArray(), native["affine-operations-points"]);
        inverse.TransformPoints(moved);
        for (var i = 0; i < original.Length; i++)
            await Assert.That(moved[i].OffsetFrom(original[i]).Length).IsLessThan(2e-13);
        var pivot = new Point3d(4, -2, 3);
        var displacement = composed.GetPivotDisplacement(pivot);
        await Compare(Components(displacement), native["affine-operations-pivot"]);
        await Assert.That(composed.WithOrigin(AsPoint(displacement)).Transform(pivot).OffsetFrom(pivot).Length).IsLessThan(2e-14);
        await Assert.That(turn.Transform(new Point3d(1, 2, 3)).OffsetFrom(new(1, 2, 3)).Length).IsLessThan(2e-14);
        await Assert.That(reflection.ThenChecked(reflection)).IsEqualTo(Transform3d.Identity);
        var negative = Transform3d.CreateUniformScale(new(1, 2, 3), -2);
        await Assert.That(negative.Transform(new Point3d(2, 1, 3))).IsEqualTo(new Point3d(-1, 4, 3));
    }

    /// <summary>Compares the box span and the outward mapped enclosure, including a rounded point and an empty box.</summary>
    [Test]
    public async Task Should_bound_every_mapped_corner_and_keep_empty_bounds()
    {
        var native = (await CurvatureSampleReference.Read())["affine-operations-bounds"];
        var box = new Bounds3d(-2, 1, 3, 4, 5, 9);
        var origin = new Point3d(11, -4, 2);
        var vector = new Vector3d(-2, 3, -.5);
        var span = box.GetProjectionSpan(origin, vector);
        await Compare([span.Min, span.Max, new Point3d(2, 3, 4).GetSignedProjection(origin, vector)], native);
        var transform = Maps().Composed;
        var image = transform.TransformBounds(box);
        await Compare([.. Components(image.Min), .. Components(image.Max)], native, 3);
        for (var k = 0; k < 8; k++)
        {
            var corner = new Point3d((k & 1) == 0 ? -2 : 4, (k & 2) == 0 ? 1 : 5, (k & 4) == 0 ? 3 : 9);
            var mapped = transform.Transform(corner);
            await Assert.That(mapped.X >= image.Min.X && mapped.X <= image.Max.X && mapped.Y >= image.Min.Y &&
                mapped.Y <= image.Max.Y && mapped.Z >= image.Min.Z && mapped.Z <= image.Max.Z).IsTrue();
        }

        var tiny = new Bounds3d(new Point3d(Math.ScaleB(1, -53), 0, 0));
        var tinyImage = Transform3d.CreateTranslation(new(1, 0, 0)).TransformBounds(tiny);
        await Compare([.. Components(tinyImage.Min), .. Components(tinyImage.Max)], native, 9);
        await Assert.That(tinyImage.Min.X).IsLessThan(1);
        await Assert.That(tinyImage.Max.X).IsGreaterThan(1);
        var empty = new Bounds3d(1, 0, 0, 0, 1, 1);
        await Assert.That(transform.TransformBounds(empty)).IsEqualTo(empty);
        await Compare([.. Components(empty.Min), .. Components(empty.Max)], native, 15);
    }

    /// <summary>Compares the regularity verdicts and verifies inversion at extreme uniform scales.</summary>
    [Test]
    public async Task Should_prove_conditioning_before_inverting()
    {
        var native = (await CurvatureSampleReference.Read())["affine-operations-regularity"];
        var nonAffine = Transform3d.FromRowVectorMatrix([1, 0, 0, 0, 0, 1, 0, .01, 0, 0, 1, 0, 0, 0, 0, 1]);
        var dependent = new Transform3d(default, new(1, 1, 0), new(1, 1, 0), new(0, 0, 1));
        var thin = Diagonal(1, 1, 1e-10);
        var tiny = Diagonal(1e-300, 1e-300, 1e-300);
        var huge = Diagonal(1e300, 1e300, 1e300);
        await Compare([
            Encode(Maps().Composed.CheckAffineRegularity()), Encode(thin.CheckAffineRegularity()),
            Encode(Diagonal(1, 1, 0).CheckAffineRegularity(0)), Encode(dependent.CheckAffineRegularity(0)),
            Encode(tiny.CheckAffineRegularity()), Encode(huge.CheckAffineRegularity()),
            Encode(nonAffine.CheckAffineRegularity(0)), Encode(Transform3d.Identity.CheckAffineRegularity(double.NaN)),
            thin.TryInvertRegularAffine(out _) ? 0 : 1, nonAffine.TryInvertRegularAffine(out _) ? 0 : 1,
        ], native);
        await Assert.That(thin.TryInvertRegularAffine(out _, 0)).IsTrue();
        foreach (var map in new[] { tiny, huge })
        {
            await Assert.That(map.TryInvertRegularAffine(out var inverse)).IsTrue();
            var sample = new Point3d(1, 2, 3);
            await Assert.That(inverse.Transform(map.Transform(sample)).OffsetFrom(sample).Length).IsLessThan(2e-15);
        }

        static double Encode(ToleranceVerdict result) => result switch
        {
            ToleranceVerdict.Yes => 1, ToleranceVerdict.No => -1, _ => 0,
        };

        static Transform3d Diagonal(double x, double y, double z) => new(default, new(x, 0, 0), new(0, y, 0), new(0, 0, z));
    }

    /// <summary>Compares rigidly moved skew and square planes and checks scale and perpendicularity after repeated rotations.</summary>
    [Test]
    public async Task Should_keep_rigid_plane_axes_and_original_uv_scales()
    {
        var native = (await CurvatureSampleReference.Read())["affine-operations-planes"];
        await Assert.That(Frame3d.TryCreateOrthonormal(default, new(0, 4, 0), default, out var fallback)).IsTrue();
        await Assert.That(Frame3d.TryCreateOrthonormal(default, new(2, 1, 3), new(-1, -4, 5), out var oriented)).IsTrue();
        await Compare([.. Components(fallback.XAxis), .. Components(fallback.YAxis), .. Components(oriented.XAxis),
            .. Components(oriented.YAxis)], native);
        var turn = Transform3d.CreateAxisRotation(default, new(0, 0, 1), Math.PI / 2);
        await Assert.That(turn.TryTransformRigidPlaneAxes(new(2, 0, 0), new(1, 3, 0), out var u, out var v)).IsTrue();
        await Compare([.. Components(u), .. Components(v)], native, 12);
        await Assert.That(Math.Abs(u.Dot(v) - 2)).IsLessThan(1e-14);
        var remote = turn.ThenChecked(Transform3d.CreateTranslation(new(1e16, 1e16, 0)));
        var plane = PlanarSurface3d.FromPoints(new(2, 1, 3), new(2.25, 1, 3), new(2, 1.5, 3)).TransformRigid(remote);
        await Compare([.. Components(plane.Origin), .. Components(plane.AxisU), .. Components(plane.AxisV)], native, 18);
        await Assert.That(plane.AxisU.Length).IsEqualTo(.25);
        await Assert.That(plane.AxisV.Length).IsEqualTo(.5);

        var tilt = Transform3d.CreateAxisRotation(default, new(1, 0, 0), 1.5e-6);
        var increment = Transform3d.CreateAxisRotation(default, new(0, 0, 1), Math.PI / 180);
        await Assert.That(tilt.TryTransformRigidPlaneAxes(new(2, 0, 0), new(0, 3, 0), out u, out v)).IsTrue();
        var maximumDot = 0d;
        for (var i = 0; i < 360; i++)
        {
            if (!increment.TryTransformRigidPlaneAxes(u, v, out u, out v))
                throw new InvalidOperationException($"Rigid rotation refused step {i}.");
            maximumDot = Math.Max(maximumDot, Math.Abs(u.Dot(v)));
        }
        await Compare([.. Components(u), .. Components(v)], native, 27);
        await Assert.That(Math.Abs(u.Length - 2)).IsLessThan(1e-12);
        await Assert.That(Math.Abs(v.Length - 3)).IsLessThan(1e-12);
        await Assert.That(maximumDot).IsLessThan(2.1e-15);
    }

    /// <summary>Checks native refusals for invalid axes, singular scaling, nonfinite values and overflow.</summary>
    [Test]
    public async Task Should_refuse_invalid_affine_inputs()
    {
        var native = (await CurvatureSampleReference.Read())["affine-operations-invalid"];
        await Assert.That(native.Take(6).All(value => value == 1)).IsTrue();
        await Assert.That(() => Transform3d.CreateTranslation(new(double.NaN, 0, 0))).Throws<ArgumentException>();
        await Assert.That(() => Transform3d.CreateAxisRotation(default, default, 1)).Throws<ArgumentException>();
        await Assert.That(() => Transform3d.CreateUniformScale(default, 0)).Throws<ArgumentException>();
        await Assert.That(() => Transform3d.CreatePlaneReflection(default, default)).Throws<ArgumentException>();
        await Assert.That(() => new Bounds3d(0, 0, 0, 2, 2, 2).GetProjectionSpan(default, new(double.MaxValue, 1, 1)))
            .Throws<ArgumentException>();
        await Assert.That(() => Transform3d.CreateTranslation(new(1, 1, 1))
            .TransformBounds(new Bounds3d(0, 0, 0, double.NaN, 1, 1))).Throws<ArgumentException>();
        var huge = Transform3d.CreateUniformScale(default, 1e300);
        await Assert.That(() => huge.ThenChecked(huge)).Throws<ArgumentException>();
    }

    private static (Transform3d Turn, Transform3d Translation, Transform3d Scale, Transform3d Reflection, Transform3d Composed) Maps()
    {
        var turn = Transform3d.CreateAxisRotation(new(1, 2, 3), new(1, -2, 2), .7);
        var translation = Transform3d.CreateTranslation(new(4, -5, 6));
        var scale = Transform3d.CreateUniformScale(new(-1, .5, 2), 2.5);
        var reflection = Transform3d.CreatePlaneReflection(new(7, 5, -1), new(0, 3, 0));
        return (turn, translation, scale, reflection, turn.ThenChecked(translation).ThenChecked(scale));
    }

    private static Point3d AsPoint(Vector3d vector) => new(vector.X, vector.Y, vector.Z);
    private static double[] Components(Point3d p) => [p.X, p.Y, p.Z];
    private static double[] Components(Vector3d v) => [v.X, v.Y, v.Z];

    private static async Task Compare(double[] values, double[] expected, int offset = 0)
    {
        for (var i = 0; i < values.Length; i++)
            await Assert.That(Math.Abs(values[i] - expected[i + offset]))
                .IsLessThan(3e-13 * (1 + Math.Abs(expected[i + offset])));
    }
}
