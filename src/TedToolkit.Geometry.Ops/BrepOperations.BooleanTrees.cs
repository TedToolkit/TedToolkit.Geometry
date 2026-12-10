// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the primitive adapter in primitive/primitive_creation/p2/access.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Evaluates postfix Boolean trees that require a B-rep in every output slot.</summary>
    /// <param name="operands">The nonempty list of present records. Each record must be a distinct object.</param>
    /// <param name="tokens">Operand indices and binary operators in postfix order.</param>
    /// <param name="cancellationToken">Cancels validation, conversion, or evaluation.</param>
    /// <returns>The tree results in stack order, followed by unreferenced operands in their original order.</returns>
    /// <remarks>Operands are immutable. Distinct record objects may contain equal geometry. A present B-rep
    /// containing only the exterior region is a valid operand and result.</remarks>
    /// <exception cref="ArgumentException">An input is missing, invalid, or repeated by reference, the operand list is empty,
    /// a token is invalid for the current stack, or the output has more slots than the operand list.</exception>
    /// <exception cref="InvalidOperationException">A tree leaves an absent result or a binary operation could not establish its result.</exception>
    /// <exception cref="NotSupportedException">A required record conversion or binary operation is unsupported.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static BrepRecord[] EvaluateBooleanTrees(ReadOnlySpan<BrepRecord?> operands, ReadOnlySpan<BrepBooleanToken> tokens,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (operands.IsEmpty)
            throw new ArgumentException("At least one operand is required.", nameof(operands));

        var distinct = new HashSet<BrepRecord>(ReferenceEqualityComparer.Instance);
        foreach (var operand in operands)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (operand is null || !distinct.Add(operand))
                throw new ArgumentException("Every operand must refer to a present, distinct record.", nameof(operands));
        }

        var input = ConvertBooleanOperands(operands, cancellationToken);
        var output = Brep.EvaluateBooleanForest(input, tokens, cancellationToken);
        // A repeated leaf can leave both an excess slot and a missing result. The primitive adapter reports the excess first.
        if (output.Length > operands.Length)
            throw new ArgumentException("The Boolean trees left more results than supplied operands.", nameof(tokens));
        if (Array.IndexOf(output, null) >= 0)
            throw new InvalidOperationException("A Boolean tree left an output slot without a B-rep.");

        var records = new BrepRecord[output.Length];
        for (var i = 0; i < output.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            records[i] = BrepConverter.ToRecordWithRadialUses(output[i]!);
        }
        return records;
    }
}
