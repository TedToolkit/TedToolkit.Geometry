// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the postfix forest and reverse fold in boolean/merge/p3.rs.

namespace TedToolkit.Geometry;

/// <summary>A binary operator in a Boolean tree was reached before two operands were on its stack.</summary>
public sealed class BrepBooleanTreeArityException : ArgumentException
{
    internal BrepBooleanTreeArityException(int available)
        : base("An operator of the Boolean tree has fewer than two operands.", "tokens") => Available = available;

    /// <summary>The number of operand slots available to the operator.</summary>
    public int Available { get; }
}

/// <summary>A reference to an operand or a binary material operation in a postfix expression.</summary>
public readonly record struct BrepBooleanToken
{
    private BrepBooleanToken(int operandIndex, BrepBooleanOperation? operation)
    {
        OperandIndex = operandIndex;
        Operation = operation;
    }

    /// <summary>Gets the operand slot for a leaf. An operation has an index of -1.</summary>
    public int OperandIndex { get; }

    /// <summary>Gets the operation for an operator token or null for a leaf.</summary>
    public BrepBooleanOperation? Operation { get; }

    /// <summary>References the specified zero-based operand slot.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The index is negative.</exception>
    public static BrepBooleanToken Operand(int index)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(index);
        return new(index, null);
    }

    /// <summary>Applies the operation to the two preceding expression results.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The operation is invalid.</exception>
    public static BrepBooleanToken Operator(BrepBooleanOperation operation)
    {
        if (operation is not (BrepBooleanOperation.Union or BrepBooleanOperation.Intersection or BrepBooleanOperation.Difference))
            throw new ArgumentOutOfRangeException(nameof(operation));
        return new(-1, operation);
    }
}

public sealed partial class Brep
{
    /// <summary>Evaluates a sequence of postfix material expressions using immutable operand snapshots.</summary>
    /// <param name="operands">The indexed snapshots. A null entry represents an absent operand.</param>
    /// <param name="tokens">Operand references and binary operators in evaluation order.</param>
    /// <param name="cancellationToken">Cancels evaluation before producing a result.</param>
    /// <returns>The remaining expression stack in insertion order, followed by unused non-null inputs in original order.</returns>
    /// <remarks>A leaf consumes its slot in the evaluation. A repeated reference to that slot pushes a null result.
    /// The caller's inputs are immutable and remain available after evaluation.</remarks>
    /// <exception cref="ArgumentException">A token references a missing slot or an operator lacks two non-null operands.</exception>
    /// <exception cref="NotSupportedException">A required binary Boolean operation is unsupported.</exception>
    /// <exception cref="InvalidOperationException">A required binary Boolean operation could not establish its result.</exception>
    /// <exception cref="OperationCanceledException">Evaluation was canceled.</exception>
    public static Brep?[] EvaluateBooleanForest(ReadOnlySpan<Brep?> operands, ReadOnlySpan<BrepBooleanToken> tokens,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var slots = operands.ToArray();
        var stack = new List<Brep?>();
        foreach (var token in tokens)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (token.Operation is not { } operation)
            {
                var index = token.OperandIndex;
                if ((uint)index >= (uint)slots.Length)
                    throw new ArgumentException("An operand index is outside the supplied slots.", nameof(tokens));
                stack.Add(slots[index]);
                slots[index] = null;
                continue;
            }
            if (stack.Count < 2)
                throw new BrepBooleanTreeArityException(stack.Count);
            if (stack[^2] is not { } first || stack[^1] is not { } second)
                throw new ArgumentException("A Boolean operator requires two non-null operands.", nameof(tokens));
            stack[^2] = Boolean(first, second, operation, cancellationToken: cancellationToken);
            stack.RemoveAt(stack.Count - 1);
        }
        foreach (var slot in slots)
            if (slot is not null)
                stack.Add(slot);
        return stack.ToArray();
    }

    /// <summary>Combines distinct snapshots by applying the same material operation from the last operand to the first.</summary>
    /// <param name="operands">At least two different snapshots.</param>
    /// <param name="operation">The operation applied to the accumulated result and the next operand.</param>
    /// <param name="cancellationToken">Cancels evaluation before producing a result.</param>
    /// <returns>The accumulated result. For difference, each earlier operand is subtracted from it in reverse order.</returns>
    /// <exception cref="ArgumentException">The inputs are too few, absent, or contain the same snapshot more than once.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The operation is invalid.</exception>
    /// <exception cref="NotSupportedException">A required binary Boolean operation is unsupported.</exception>
    /// <exception cref="InvalidOperationException">A required binary Boolean operation could not establish its result.</exception>
    /// <exception cref="OperationCanceledException">Evaluation was canceled.</exception>
    public static Brep FoldBoolean(ReadOnlySpan<Brep?> operands, BrepBooleanOperation operation, CancellationToken cancellationToken = default)
    {
        if (operands.Length < 2)
            throw new ArgumentException("At least two operands are required.", nameof(operands));
        if (operation is not (BrepBooleanOperation.Union or BrepBooleanOperation.Intersection or BrepBooleanOperation.Difference))
            throw new ArgumentOutOfRangeException(nameof(operation));
        var distinct = new HashSet<Brep>(ReferenceEqualityComparer.Instance);
        foreach (var operand in operands)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (operand is null || !distinct.Add(operand))
                throw new ArgumentException("All operands must be present and refer to distinct snapshots.", nameof(operands));
        }
        var result = operands[^1]!;
        for (var i = operands.Length - 2; i >= 0; i--)
            result = Boolean(result, operands[i]!, operation, cancellationToken: cancellationToken);
        return result;
    }
}
