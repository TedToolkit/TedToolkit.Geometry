using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class KnotEditingTests
{
    /// <summary>Checks the candidate's whole-domain bound and the knot removal decision.</summary>
    [Test]
    [Arguments("restored", 3.3, 1e-9)]
    [Arguments("required", 4d, 1e-6)]
    [Arguments("loose", 4d, 10d)]
    [Arguments("zero", 3.3, 0d)]
    public async Task Should_accept_removal_only_within_the_certified_bound(string name, double parameter, double tolerance)
    {
        var plain = CreateSpline(false);
        var source = name is "restored" or "zero" ? CurveOperations.InsertKnot(plain, 3.3) : plain;
        var native = (await ReadNative())[$"remove-{name}"];
        var result = CurveOperations.RemoveKnot(source, parameter, tolerance);
        await CompareCertifiedEdit(source, result, native);
    }

    /// <summary>Checks the native degree edit, the certificate, and the edited record's control net.</summary>
    [Test]
    [Arguments("raised", 5, 0d)]
    [Arguments("identical", 3, 0d)]
    [Arguments("back", 3, 1e-9)]
    [Arguments("required", 2, 1e-6)]
    [Arguments("loose", 2, 10d)]
    [Arguments("twice", 1, 10d)]
    [Arguments("rational", 4, 0d)]
    public async Task Should_match_certified_degree_edits(string name, int degree, double tolerance)
    {
        var original = CreateSpline(name == "rational");
        var source = name == "back" ? CurveOperations.SetDegree(original, 5, 0).Curve! : original;
        var native = (await ReadNative())[$"degree-{name}"];
        var result = CurveOperations.SetDegree(source, degree, tolerance);

        await CompareCertifiedEdit(source, result, native);
        if (name == "identical")
            await Assert.That(ReferenceEquals(result.Curve, source)).IsTrue();
        if (name == "rational")
            await CompareShape(CurveConverter.ToKernel(source), CurveConverter.ToKernel(result.Curve!));
    }

    /// <summary>Checks that unsupported input and invalid tolerances fail before an edit changes the curve.</summary>
    [Test]
    public async Task Should_reject_invalid_certified_edits()
    {
        var plain = (SplineCurveRecord)CreateSpline(false);
        var rational = CreateSpline(true);
        var periodic = plain with { Knots = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9] };
        var expected = (await ReadNative())["certificate-invalid"];
        Action missingKnot = () => CurveOperations.RemoveKnot(plain, 3, 1);
        Action rationalRemoval = () => CurveOperations.RemoveKnot(rational, 4, 1);
        Action rationalReduction = () => CurveOperations.SetDegree(rational, 2, 1);
        Action unclamped = () => CurveOperations.SetDegree(periodic, 4, 0);
        Action degreePastLimit = () => CurveOperations.SetDegree(plain, 17, 0);
        Action invalidTolerance = () => CurveOperations.SetDegree(plain, 4, double.NaN);
        await Assert.That(expected.All(value => value == 1)).IsTrue();
        await Assert.That(missingKnot).Throws<ArgumentOutOfRangeException>();
        await Assert.That(rationalRemoval).Throws<ArgumentException>();
        await Assert.That(rationalReduction).Throws<ArgumentException>();
        await Assert.That(unclamped).Throws<ArgumentException>();
        await Assert.That(degreePastLimit).Throws<ArgumentOutOfRangeException>();
        await Assert.That(invalidTolerance).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task CompareCertifiedEdit(CurveRecord source, SplineEditResult actual, double[] expected)
    {
        var status = expected[0] switch { 0 => SplineEditStatus.Success, 1 => SplineEditStatus.PastTolerance, _ => SplineEditStatus.NoEffect };
        await Assert.That(actual.Status).IsEqualTo(status);
        if (expected.Length == 1 || expected[1] < 0)
            await Assert.That(actual.DeviationBound.HasValue).IsFalse();
        else
            await Assert.That(actual.DeviationBound ?? -1).IsEqualTo(expected[1]).Within(3e-14);
        if (status != SplineEditStatus.Success)
        {
            await Assert.That(actual.Curve).IsNull();
            return;
        }

        await CompareControls(Values(actual.Curve!), expected[2..]);
        if (actual.DeviationBound is not { } bound)
            return;
        var original = CurveConverter.ToKernel(source);
        var changed = CurveConverter.ToKernel(actual.Curve!);
        for (var i = 0; i <= 40; i++)
        {
            var t = i == 40 ? original.DomainEnd : original.DomainStart + (original.DomainEnd - original.DomainStart) * i / 40;
            var distance = changed.Evaluate(t).OffsetFrom(original.Evaluate(t)).Length;
            await Assert.That(distance).IsLessThanOrEqualTo(bound);
        }
    }
}
