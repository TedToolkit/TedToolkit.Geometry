using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.ConstraintOperationsTests;

internal sealed class WritePointOnCurveResidualsTests
{
    /// <summary>Refuses a short destination without changing the caller's existing residuals.</summary>
    [Test]
    [Arguments(2, 2)]
    [Arguments(3, 1)]
    [Arguments(0, 0)]
    public async Task Should_leave_a_short_buffer_untouched(int operandCount, int length)
    {
        var operands = new ConstraintVector3d<ConstraintReal>[operandCount];
        var residuals = Enumerable.Repeat(new ConstraintReal(42), length).ToArray();
        await Assert.That(() => ConstraintOperations.WritePointOnCurveResiduals(default, operands, residuals))
            .Throws<ArgumentException>();
        foreach (var residual in residuals)
            await Assert.That(residual.Value).IsEqualTo(42d);
    }

    /// <summary>Preserves the supplied derivative buffer when it is too short.</summary>
    [Test]
    public async Task Should_refuse_a_short_derivative_buffer()
    {
        var scalar = ConstraintDual.Variable(2, ConstraintDual.DerivativeCount - 1);
        var destination = new[] { 42d };
        await Assert.That(() => scalar.CopyDerivatives(destination)).Throws<ArgumentException>();
        await Assert.That(destination[0]).IsEqualTo(42d);
        await Assert.That(() => ConstraintDual.Variable(0, ConstraintDual.DerivativeCount)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => scalar.GetDerivative(-1)).Throws<ArgumentOutOfRangeException>();
    }
}
