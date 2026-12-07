namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

public sealed class SetbackPatchConvexityTests
{
    private static readonly Vector3d Vertical = new(0, 0, 1);
    private static readonly (int U, int V, int OtherU, int OtherV)[] ProductDegrees =
        [(0, 0, 0, 0), (0, 3, 2, 0), (1, 1, 9, 9), (3, 9, 12, 27), (9, 9, 9, 9), (2, 5, 0, 7)];

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    public async Task Should_multiply_the_pinned_test_tensors_coefficient_for_coefficient(int index)
    {
        var native = (await ReadNative())[$"product-{index}"];
        var random = new SampleGenerator(1557);
        BernsteinTensor first = null!;
        BernsteinTensor second = null!;
        for (var i = 0; i <= index; i++)
        {
            var (u, v, otherU, otherV) = ProductDegrees[i];
            first = random.Tensor(u, v);
            second = random.Tensor(otherU, otherV);
        }
        var products = new BernsteinTensor.Products();
        var product = products.Multiply(first, second);
        await Compare(product, native, stride: 1, relativeTolerance: 0);
        var scaled = products.Multiply(products.Scale(first), products.Scale(second));
        await Assert.That(product.Controls.SequenceEqual(scaled.Controls)).IsTrue();
    }

    [Test]
    public async Task Should_subdivide_in_native_order_and_distinguish_an_unresolved_sign_from_a_negative_witness()
    {
        var native = await ReadNative();
        var sign = native["subdivision"];
        var nonnegative = Quadratic(.25);
        var negative = Quadratic(.21);
        await Assert.That((int)nonnegative.CheckNonnegative(0, 0)).IsEqualTo((int)sign[0]);
        await Assert.That((int)nonnegative.CheckNonnegative(0, 1)).IsEqualTo((int)sign[1]);
        await Assert.That((int)negative.CheckNonnegative(0, 0)).IsEqualTo((int)sign[2]);
        await Assert.That((int)negative.CheckNonnegative(0, 1)).IsEqualTo((int)sign[3]);

        var pieces = new BernsteinTensor(2, 1, [0, 2, -1, 3, 8, .5]).Subdivide(2);
        var controls = pieces.SelectMany(piece => piece.Controls.ToArray()).ToArray();
        await Assert.That(pieces.Length).IsEqualTo(16);
        await Assert.That(controls.AsSpan().SequenceEqual(native["piece-order"])).IsTrue();

        static BernsteinTensor Quadratic(double s) => new(2, 1, [s, s, s - .5, s - .5, s, s]);
    }

    [Test]
    public async Task Should_match_rational_affine_determinants_and_the_cartesian_curvature_identity()
    {
        var native = await ReadNative();
        var patch = CreateRationalPatch();
        var axis = new Vector3d(.3, -.2, 1);
        double[] variables = [1, .11, 2, 0, 3, -.07, 4, .05, 5, -.2];
        var affine = SetbackPatchConvexity.ReadAffineCurvature(patch, axis);
        await Compare(affine.Base.Orientation, native["orientation"], 17);
        var moved = patch.Evaluate(variables, axis);
        var actual = SetbackPatchConvexity.ReadCurvature(moved, axis);
        var basis = Components(affine.Base);
        var numerators = Components(actual);
        for (var k = 0; k < 3; k++)
        {
            await Compare(basis[k], native[$"base-{k}"], 17);
            for (var j = 0; j < patch.Heights.Length; j++)
                await Compare(affine.HeightTerms[k][j], native[$"term-{k}-{j}"], 17);
            await Compare(numerators[k], native[$"evaluated-{k}"], 17);
        }
        await Compare(actual.Orientation, native["evaluated-3"], 17);

        var surface = moved.ToSurface();
        var weights = new BernsteinTensor(moved.DegreeU, moved.DegreeV,
            moved.Controls.ToArray().Select(point => point.Weight).ToArray());
        var points = native["surface"];
        (double U, double V)[] chart = [(0, 0), (.23, .71), (.7, .6), (1, 1)];
        for (var i = 0; i < chart.Length; i++)
        {
            var (u, v) = chart[i];
            var jet = surface.EvaluateJet(u, v);
            var nativePoint = new Point3d(points[3 * i], points[3 * i + 1], points[3 * i + 2]);
            await Assert.That(jet.Position.OffsetFrom(nativePoint).Length).IsLessThan(1e-12);
            var w = Value(weights, u, v);
            var normal = jet.DerivativeU.Cross(jet.DerivativeV);
            var orientation = -Math.Pow(w, 3) * normal.Dot(axis);
            await Assert.That(Value(actual.Orientation, u, v)).IsEqualTo(orientation).Within(1e-9);
            await Assert.That(Value(affine.Base.Orientation, u, v)).IsEqualTo(orientation).Within(1e-9);

            Vector3d[] derivatives = [jet.DerivativeUU, jet.DerivativeUV, jet.DerivativeVV];
            for (var k = 0; k < 3; k++)
            {
                var curvature = -Math.Pow(w, 4) * normal.Dot(derivatives[k]);
                var reconstructed = Value(basis[k], u, v);
                for (var j = 0; j < patch.Heights.Length; j++)
                    reconstructed += variables[patch.Heights[j].Variable] * Value(affine.HeightTerms[k][j], u, v);
                await Assert.That(Value(numerators[k], u, v)).IsEqualTo(curvature).Within(1e-8);
                await Assert.That(reconstructed).IsEqualTo(curvature).Within(1e-8);
            }
        }
    }

    [Test]
    [Arguments("bowl")]
    [Arguments("reversed")]
    [Arguments("seamed")]
    [Arguments("saddle")]
    [Arguments("twist")]
    [Arguments("fold")]
    public async Task Should_match_native_convexity_and_seam_decisions_before_and_after_rigid_placement(string kind)
    {
        var native = (await ReadNative())[kind];
        var transform = Transform3d.Identity.Rotate(new(1, -.5, 2), .41).Translate(new(2, 3, -5));
        foreach (var placement in new[] { Transform3d.Identity, transform })
        {
            var axis = placement.Transform(Vertical);
            var patch = Graph(kind, placement);
            var seams = SetbackPatchConvexity.ReadPlanarSeams([patch], 1, [new(placement.Origin, axis)], [0]);
            await Assert.That(seams[0]).IsEqualTo(native[0] == 1);
            await Assert.That(seams[1]).IsEqualTo(native[1] == 1);
            var failure = SetbackPatchConvexity.FindFirstUncertified([patch], seams, axis);
            await Assert.That(failure ?? -1).IsEqualTo((int)native[2]);
            await Assert.That(failure is null).IsEqualTo(kind is "bowl" or "reversed" or "seamed");
        }
    }

    [Test]
    public async Task Should_return_the_first_uncertified_patch_in_fill_order()
    {
        var native = await ReadNative();
        string[] names = ["bowl", "reversed", "seamed", "saddle", "twist", "fold"];
        var patches = Array.ConvertAll(names, name => Graph(name, Transform3d.Identity));
        var failure = SetbackPatchConvexity.FindFirstUncertified(patches, [], Vertical);
        await Assert.That(failure ?? -1).IsEqualTo((int)native["first-failure"][0]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("setback_certificate", "TEDTOOLKIT_SETBACK_CERTIFICATE_REFERENCE");

    private static BernsteinTensor[] Components(SetbackCurvatureNumerators form) => [form.L, form.M, form.N];

    private static async Task Compare(BernsteinTensor tensor, double[] native, int stride, double relativeTolerance = 5e-12)
    {
        await Assert.That(tensor.DegreeU).IsEqualTo((int)native[0]);
        await Assert.That(tensor.DegreeV).IsEqualTo((int)native[1]);
        var controls = tensor.Controls.ToArray();
        var sample = 2;
        for (var i = 0; i < controls.Length; i += stride)
            await CheckOne(controls[i], native[sample++]);
        if ((controls.Length - 1) % stride != 0)
            await CheckOne(controls[^1], native[sample++]);
        await Assert.That(sample).IsEqualTo(native.Length);

        async Task CheckOne(double value, double expected)
        {
            if (relativeTolerance == 0)
                await Assert.That(BitConverter.DoubleToInt64Bits(value)).IsEqualTo(BitConverter.DoubleToInt64Bits(expected));
            else
                await Assert.That(value).IsEqualTo(expected).Within(relativeTolerance * Math.Max(1, Math.Abs(expected)));
        }
    }

    private static double Value(BernsteinTensor tensor, double u, double v)
    {
        Span<double> column = stackalloc double[tensor.DegreeU + 1];
        Span<double> work = stackalloc double[Math.Max(tensor.DegreeU, tensor.DegreeV) + 1];
        var width = tensor.DegreeV + 1;
        for (var i = 0; i < column.Length; i++)
            column[i] = BSplineCurve.EvaluateBernstein(tensor.Controls.Slice(i * width, width), v, work[..width]);
        return BSplineCurve.EvaluateBernstein(column, u, work[..column.Length]);
    }

    private static SetbackAffinePatch CreateRationalPatch()
    {
        var random = new SampleGenerator(14460);
        var controls = new HomogeneousPoint3d[32];
        for (var i = 0; i <= 3; i++)
        for (var j = 0; j <= 7; j++)
        {
            var w = 1 + .5 * random.Next();
            var x = i + .1 * random.Next();
            var y = j + .1 * random.Next();
            var z = .3 * random.Next();
            controls[i * 8 + j] = HomogeneousPoint3d.FromCartesian(new(x + 20, y - 7, z + 3), w);
        }
        var heights = new SetbackHeightBasis[5];
        for (var i = 0; i < 4; i++)
            heights[i] = new(2 * i + 1, random.Tensor(3, 7));
        var single = new double[32];
        single[9] = 1;
        heights[4] = new(9, new(3, 7, single));
        return new(new(3, 7, controls), heights);
    }

    private static SetbackBezierNet Graph(string name, Transform3d placement)
    {
        var points = new HomogeneousPoint3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        {
            var u = i / 2d;
            var v = j / 2d;
            var u2 = i == 2 ? 1d : 0d;
            var v2 = j == 2 ? 1d : 0d;
            var (x, z) = name switch
            {
                "bowl" => (u, u2 + v2),
                "reversed" => (1 - u, (i == 0 ? 1 : 0) + v2),
                "seamed" => (u, v2 * (1 + .2 * u2)),
                "saddle" => (u, u2 - v2),
                "twist" => (u, u * v),
                "fold" => (i == 1 ? -1d : 1d, u),
                _ => throw new ArgumentOutOfRangeException(nameof(name)),
            };
            points[i * 3 + j] = HomogeneousPoint3d.FromCartesian(placement.Transform(new Point3d(x, v, z)));
        }
        return new(2, 2, points);
    }

    private sealed class SampleGenerator(ulong state)
    {
        internal double Next()
        {
            state = unchecked(state * 6364136223846793005UL + 1442695040888963407UL);
            var value = (state >> 11) / (double)(1UL << 53) * 2 - 1;
            return (state % 11) switch { 0 => 0, 1 => -0d, _ => value };
        }

        internal BernsteinTensor Tensor(int u, int v)
        {
            var controls = new double[(u + 1) * (v + 1)];
            for (var i = 0; i < controls.Length; i++)
                controls[i] = Next();
            return new(u, v, controls);
        }
    }
}
