namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceCertificationTests
{
    [Test]
    [Arguments("affine")]
    [Arguments("plane-clamped")]
    [Arguments("left-on-knot")]
    [Arguments("after-knot")]
    [Arguments("end-knot")]
    [Arguments("outside")]
    [Arguments("invalid-uv")]
    [Arguments("rational")]
    [Arguments("collapsed")]
    public async Task Should_enclose_the_native_point_and_exact_normal(string name)
    {
        var references = await ReadNative();
        var (surface, uv) = CreateCase(name);
        var row = references[name];
        var hasPoint = surface.TryGetPointBounds(uv, out var bounds);
        await Assert.That(hasPoint).IsEqualTo(row[0] == 1);
        if (hasPoint)
        {
            await Assert.That(bounds.Contains(surface.Evaluate(uv.X, uv.Y), 2e-14)).IsTrue();
            for (var axis = 0; axis < 3; axis++)
            {
                var interval = bounds.GetAxis(axis);
                var low = row[1 + axis * 2];
                var high = row[2 + axis * 2];
                await Assert.That(interval.Min <= high && interval.Max >= low).IsTrue();
                await Assert.That(interval.Length).IsLessThan(1e-12);
            }
        }
        else
            await Assert.That(bounds.IsInitial).IsTrue();

        var hasNormal = surface.TryGetCertifiedNormal(uv, out var normal);
        await Assert.That(hasNormal).IsEqualTo(row[7] == 1);
        if (!hasNormal)
            return;

        var native = new Vector3d(row[8], row[9], row[10]);
        await Assert.That(normal.Direction.Subtract(native).Length)
            .IsLessThanOrEqualTo(normal.ErrorBound + row[11] + 2e-15);
        await Assert.That(normal.ErrorBound).IsLessThan(1e-12);
        if (name == "left-on-knot")
        {
            // The exact certificate uses the incoming span even when the native evaluator reports the outgoing normal.
            await Assert.That(normal.Direction).IsEqualTo(new Vector3d(0, 0, 1));
            var spline = (BSplineSurface)surface;
            var (_, u, v) = spline.EvaluateWithDerivatives(uv.X, uv.Y);
            await Assert.That(u.Cross(v).TryNormalizeDirection(out var right)).IsTrue();
            await Assert.That(right.Subtract(normal.Direction).Length).IsGreaterThan(.7);
        }
    }

    [Test]
    [Arguments("moved-normal")]
    [Arguments("wrong-sense")]
    [Arguments("reversed-sense")]
    [Arguments("zero-normal")]
    public async Task Should_measure_a_supplied_vector_in_the_requested_sense(string name)
    {
        var references = await ReadNative();
        var row = references[name];
        var face = CreatePlane();
        var vector = name switch
        {
            "moved-normal" => new Vector3d(.001, -.8, .6),
            "zero-normal" => default,
            _ => new Vector3d(0, .8, -.6),
        };
        var reversed = name == "reversed-sense";
        var accepted = face.TryCertifyNormal(default, vector, out var error, reversed);
        await Assert.That(accepted).IsEqualTo(row[0] == 1);
        await Assert.That(error).IsEqualTo(row[1]).Within(1e-13);
        if (name == "moved-normal")
            await Assert.That(error).IsGreaterThanOrEqualTo(.001);
        if (reversed)
        {
            await Assert.That(face.TryGetCertifiedNormal(default, out var result, reversed: true)).IsTrue();
            await Assert.That(result.Direction.Subtract(vector).Length).IsLessThanOrEqualTo(result.ErrorBound);
        }
    }

    [Test]
    public async Task Should_certify_equivalent_positive_weight_homogeneous_nets()
    {
        var rational = CreateRational();
        HomogeneousPoint3d[] controls =
        [
            new(new(0, 0, 0), 1), new(new(0, 1, 1), 1), new(new(2, 0, 2), 2),
            new(new(1, 1, 1.5), 1), new(new(8, 0, 0), 4), new(new(4, 2, 1), 2),
        ];
        var homogeneous = new HomogeneousBSplineSurface(2, 1, controls, rational.KnotsU, rational.KnotsV);
        var uv = new Point2d(.17, .63);
        await Assert.That(homogeneous.TryGetPointBounds(uv, out var bounds)).IsTrue();
        await Assert.That(bounds.Contains(rational.Evaluate(uv.X, uv.Y))).IsTrue();
        await Assert.That(homogeneous.TryGetCertifiedNormal(uv, out var normal)).IsTrue();
        await Assert.That(rational.TryGetCertifiedNormal(uv, out var cartesian)).IsTrue();
        await Assert.That(normal.Direction.Subtract(cartesian.Direction).Length)
            .IsLessThanOrEqualTo(normal.ErrorBound + cartesian.ErrorBound);

        controls[0] = new(default, 0);
        var pole = new HomogeneousBSplineSurface(2, 1, controls, rational.KnotsU, rational.KnotsV);
        await Assert.That(pole.TryGetPointBounds(new(-1, 0), out _)).IsFalse();
        await Assert.That(pole.TryGetCertifiedNormal(new(-1, 0), out _)).IsFalse();
    }

    private static (ISurface3d Surface, Point2d Uv) CreateCase(string name) => name switch
    {
        "affine" => (CreatePlane(), new(.24, -.31)),
        // The native Plane owns a finite domain. The C# plane represents an unbounded affine chart.
        "plane-clamped" => (CreatePlane(), new(1, -1)),
        "left-on-knot" => (CreateFold(), new(.5, .25)),
        "after-knot" => (CreateFold(), new(.75, .25)),
        "end-knot" => (CreateFold(), new(1, 1)),
        "outside" => (CreateFold(), new(-.2, 0)),
        "invalid-uv" => (CreateFold(), new(double.NaN, 0)),
        "rational" => (CreateRational(), new(.17, .63)),
        "collapsed" => (new BSplineSurface(1, 1, [default, default, new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]), new(0, .5)),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static PlanarSurface3d CreatePlane() => new(new(3, 5, -7), new(2, 0, 0), new(0, 2.4, 3.2));

    private static BSplineSurface CreateFold() => new(1, 1,
        [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0), new(2, 0, 1), new(2, 1, 1)],
        [0, 0, .5, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface CreateRational() => new(2, 1,
        [default, new(0, 1, 1), new(1, 0, 1), new(1, 1, 1.5), new(2, 0, 0), new(2, 1, .5)],
        [-1, -1, -1, 2, 2, 2], [0, 0, 1, 1], [1, 1, 2, 1, 4, 2]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("surface_certification", "TEDTOOLKIT_SURFACE_CERTIFICATION_REFERENCE");
}
