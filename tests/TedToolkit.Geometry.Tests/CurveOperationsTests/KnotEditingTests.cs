using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class KnotEditingTests
{
    /// <summary>Checks the inserted knot, refined controls, and evaluation in the original parameters.</summary>
    [Test]
    [Arguments("plain", 3.3, false)]
    [Arguments("existing", 4d, false)]
    [Arguments("rational", 5.1, true)]
    public async Task Should_insert_one_knot_and_preserve_the_curve(string name, double parameter, bool rational)
    {
        var source = CreateSpline(rational);
        var edited = CurveOperations.InsertKnot(source, parameter);
        await CompareControls(Values(edited), (await ReadNative())[$"insert-{name}"]);
        await CompareShape(CurveConverter.ToKernel(source), CurveConverter.ToKernel(edited));
    }

    /// <summary>Checks the split pieces, with and without the domain-relative snap to an existing knot.</summary>
    [Test]
    [Arguments("plain", 4.25, false)]
    [Arguments("exact", 6d, false)]
    [Arguments("snap", 4.000005, false)]
    [Arguments("unsnapped", 4.000007, false)]
    [Arguments("rational", 5.1, true)]
    public async Task Should_split_into_clamped_pieces_with_the_same_parameterization(string name, double parameter, bool rational)
    {
        var source = CreateSpline(rational);
        var (left, right) = CurveOperations.SplitAt(source, parameter);
        await CompareControls([.. Values(left), .. Values(right)], (await ReadNative())[$"split-{name}"]);
        var original = CurveConverter.ToKernel(source);
        var low = CurveConverter.ToKernel(left);
        var high = CurveConverter.ToKernel(right);
        await Assert.That(low.DomainStart).IsEqualTo(original.DomainStart);
        await Assert.That(low.DomainEnd).IsEqualTo(high.DomainStart);
        await Assert.That(high.DomainEnd).IsEqualTo(original.DomainEnd);
        await CompareShape(original, low);
        await CompareShape(original, high);
    }

    /// <summary>Checks rejection at a full-multiplicity knot, at endpoints, and on unclamped splines.</summary>
    [Test]
    public async Task Should_refuse_invalid_edit_parameters_and_an_unclamped_spline()
    {
        var plain = (SplineCurveRecord)CreateSpline(false);
        var full = CurveOperations.InsertKnot(CurveOperations.InsertKnot(plain, 4), 4);
        var periodic = plain with { Knots = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9] };
        var expected = (await ReadNative())["edit-invalid"];
        var attempts = new (Action Edit, bool OutOfRange)[]
        {
            (() => CurveOperations.InsertKnot(full, 4), false),
            (() => CurveOperations.InsertKnot(plain, 2), true),
            (() => CurveOperations.SplitAt(plain, 2.000001), true),
            (() => CurveOperations.SplitAt(plain, 8), true),
            (() => CurveOperations.SplitAt(periodic, 4.5), false),
        };
        for (var i = 0; i < attempts.Length; i++)
        {
            await Assert.That(expected[i]).IsEqualTo(1d);
            if (attempts[i].OutOfRange)
                await Assert.That(attempts[i].Edit).Throws<ArgumentOutOfRangeException>();
            else
                await Assert.That(attempts[i].Edit).Throws<ArgumentException>();
        }
    }

    private static CurveRecord CreateSpline(bool rational)
    {
        var plain = new SplineCurveRecord(3, [default, new(1, 2, 0), new(2, -1, 0), new(3, 3, 0), new(4, 0, 1), new(5, 1, 0)],
            [2, 2, 2, 2, 4, 6, 8, 8, 8, 8], []);
        if (!rational)
            return plain;
        double[] weights = [1, 2, .5, 1.5, 3, 1];
        return new HomogeneousSplineCurveRecord(3, [.. plain.Controls.Zip(weights,
            (p, w) => new HomogeneousCoordinate3(new(p.X * w, p.Y * w, p.Z * w), w))], plain.Knots);
    }

    private static double[] Values(CurveRecord curve) => curve switch
    {
        SplineCurveRecord spline => [spline.Knots.Length, spline.Controls.Length, 0, .. spline.Knots,
            .. spline.Controls.SelectMany(p => new[] { p.X, p.Y, p.Z })],
        HomogeneousSplineCurveRecord spline => [spline.Knots.Length, spline.Controls.Length, 1, .. spline.Knots,
            .. spline.Controls.SelectMany(p => new[] { p.Numerator.X, p.Numerator.Y, p.Numerator.Z, p.Weight })],
        _ => throw new InvalidOperationException("Expected a spline record."),
    };

    private static async Task CompareControls(double[] actual, double[] expected)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-13).Because($"record field {i}");
    }

    private static async Task CompareShape(ICurve3d original, ICurve3d part)
    {
        for (var i = 0; i <= 20; i++)
        {
            var t = i == 20 ? part.DomainEnd : part.DomainStart + (part.DomainEnd - part.DomainStart) * i / 20;
            await Assert.That(part.Evaluate(t).OffsetFrom(original.Evaluate(t)).Length).IsLessThan(1e-12);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
