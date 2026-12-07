using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Combines the bounded regions of two portable coplanar polygonal sheets.</summary>
    /// <param name="first">The first sheet or an empty body.</param>
    /// <param name="second">The second sheet or an empty body.</param>
    /// <param name="operation">The rule for retaining regions.</param>
    /// <param name="tolerance">The positive model-space tolerance for identifying a common plane.</param>
    /// <param name="cancellationToken">Cancels conversion and contour construction.</param>
    /// <returns>The portable sheet or an exterior-only empty result.</returns>
    public static BrepRecord BooleanPlanar(BrepRecord first, BrepRecord second, PlanarBooleanOperation operation,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var a = BrepConverter.ToKernel(first, validateTopology: true);
        var b = ReferenceEquals(first, second) ? a : BrepConverter.ToKernel(second, validateTopology: true);
        return BrepConverter.ToRecordWithRadialUses(Brep.BooleanPlanar(a, b, operation, tolerance, cancellationToken));
    }

    /// <summary>Evaluates postfix material expressions using portable B-rep snapshots.</summary>
    /// <param name="operands">The indexed records. A null entry represents an absent operand.</param>
    /// <param name="tokens">Operand references and binary operators in evaluation order.</param>
    /// <param name="cancellationToken">Cancels conversion and evaluation.</param>
    /// <returns>The expression results and unused non-null inputs in the order defined by <see cref="Brep.EvaluateBooleanForest"/>.</returns>
    public static BrepRecord?[] EvaluateBooleanForest(ReadOnlySpan<BrepRecord?> operands, ReadOnlySpan<BrepBooleanToken> tokens,
        CancellationToken cancellationToken = default)
    {
        var input = ConvertBooleanOperands(operands, cancellationToken);
        var output = Brep.EvaluateBooleanForest(input, tokens, cancellationToken);
        return Array.ConvertAll(output, body => body is null ? null : BrepConverter.ToRecordWithRadialUses(body));
    }

    /// <summary>Combines portable snapshots from the last operand to the first.</summary>
    /// <param name="operands">At least two distinct records.</param>
    /// <param name="operation">The material operation applied to the accumulated result and the next operand.</param>
    /// <param name="cancellationToken">Cancels conversion and evaluation.</param>
    /// <returns>The portable accumulated result.</returns>
    public static BrepRecord FoldBoolean(ReadOnlySpan<BrepRecord?> operands, BrepBooleanOperation operation,
        CancellationToken cancellationToken = default)
    {
        var input = ConvertBooleanOperands(operands, cancellationToken);
        return BrepConverter.ToRecordWithRadialUses(Brep.FoldBoolean(input, operation, cancellationToken));
    }

    private static Brep?[] ConvertBooleanOperands(ReadOnlySpan<BrepRecord?> operands, CancellationToken cancellationToken)
    {
        var snapshots = new Dictionary<BrepRecord, Brep>(ReferenceEqualityComparer.Instance);
        var input = new Brep?[operands.Length];
        for (var i = 0; i < input.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (operands[i] is not { } record)
                continue;
            if (!snapshots.TryGetValue(record, out var body))
                snapshots.Add(record, body = BrepConverter.ToKernel(record, validateTopology: true));
            input[i] = body;
        }
        return input;
    }
}
