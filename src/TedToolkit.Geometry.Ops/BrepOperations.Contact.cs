// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/contact.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A certified bracket for the distance between two modeled boundaries.</summary>
/// <param name="LowerBound">A nonnegative lower bound in model units.</param>
/// <param name="UpperBound">A finite upper bound in model units, rounded outward.</param>
/// <param name="Witness">The model-space witness points in operand order.</param>
public readonly record struct BrepBoundaryGap(double LowerBound, double UpperBound, (Coordinate3 First, Coordinate3 Second) Witness);

/// <summary>The distance search exhausted its available work before proving the requested answer.</summary>
public sealed class BrepContactUndeterminedException : InvalidOperationException
{
    internal BrepContactUndeterminedException(int operandIndex, BrepBoundaryDistance distance)
        : base($"The boundary-distance bracket for operand {operandIndex} did not prove the requested answer.")
    {
        OperandIndex = operandIndex;
        LowerBound = distance.LowerBound;
        UpperBound = distance.UpperBound;
    }

    /// <summary>Gets the zero-based index of the unresolved operand.</summary>
    public int OperandIndex { get; }

    /// <summary>Gets the best certified distance lower bound in model units.</summary>
    public double LowerBound { get; }

    /// <summary>Gets the best upper bound in model units, or positive infinity when no witness was found.</summary>
    public double UpperBound { get; }
}

public static partial class BrepOperations
{
    /// <summary>Tests whether two recorded bodies share material or their boundaries lie within a tolerance.</summary>
    /// <param name="first">The first body, with at least one modeled face.</param>
    /// <param name="second">The second body, with at least one modeled face.</param>
    /// <param name="tolerance">The finite positive proximity threshold in model units.</param>
    /// <returns>True when the bodies meet and false when separation is proved.</returns>
    /// <exception cref="BrepContactUndeterminedException">The available evidence cannot decide contact.</exception>
    public static bool Meets(BrepRecord first, BrepRecord second, double tolerance)
    {
        var body = BrepConverter.ToKernel(first);
        var other = ReferenceEquals(first, second) ? body : BrepConverter.ToKernel(second);
        return ReadVerdict(body.ClassifyContact(other, tolerance), 0);
    }

    /// <summary>Tests one recorded body against a sequence of bodies at individual tolerances.</summary>
    /// <param name="first">The common body, prepared once for the complete batch.</param>
    /// <param name="others">The bodies and their finite positive proximity thresholds, in input order.</param>
    /// <returns>One proved verdict per operand, in input order.</returns>
    /// <exception cref="BrepContactUndeterminedException">A contact verdict is unresolved. The exception identifies the first unresolved operand.</exception>
    public static bool[] MeetsEach(BrepRecord first, ReadOnlySpan<(BrepRecord Body, double Tolerance)> others)
    {
        var body = BrepConverter.ToKernel(first);
        var prepared = body.PrepareContact();
        var contacts = new BrepContactResult[others.Length];
        var bodies = new Dictionary<BrepRecord, Brep>(ReferenceEqualityComparer.Instance) { [first] = body };
        for (var i = 0; i < others.Length; i++)
        {
            var (record, tolerance) = others[i];
            ArgumentNullException.ThrowIfNull(record);
            if (!bodies.TryGetValue(record, out var other))
            {
                other = BrepConverter.ToKernel(record);
                bodies.Add(record, other);
            }
            contacts[i] = prepared.ClassifyContact(other, tolerance);
        }

        var result = new bool[contacts.Length];
        for (var i = 0; i < contacts.Length; i++)
            result[i] = ReadVerdict(contacts[i], i);
        return result;
    }

    /// <summary>Certifies the closest distance between the modeled boundaries of two recorded bodies.</summary>
    /// <param name="first">The first body, with at least one modeled face.</param>
    /// <param name="second">The second body, with at least one modeled face.</param>
    /// <param name="accuracy">The finite positive relative bracket width. Below one model unit the width is absolute.</param>
    /// <returns>The certified bracket and a pair of boundary witnesses.</returns>
    /// <exception cref="BrepContactUndeterminedException">No bracket of the requested width could be proved.</exception>
    public static BrepBoundaryGap GetBoundaryDistance(BrepRecord first, BrepRecord second, double accuracy = 1e-6)
    {
        var body = BrepConverter.ToKernel(first);
        var other = ReferenceEquals(first, second) ? body : BrepConverter.ToKernel(second);
        var bracket = body.GetBoundaryDistance(other, accuracy);
        if (bracket.Witness is not { } witness || !bracket.IsAccurate(accuracy))
            throw new BrepContactUndeterminedException(0, bracket);

        var (a, b) = (witness.First.Point, witness.Second.Point);
        return new(bracket.LowerBound, bracket.UpperBound, (new(a.X, a.Y, a.Z), new(b.X, b.Y, b.Z)));
    }

    private static bool ReadVerdict(BrepContactResult contact, int index) => contact.Kind switch
    {
        BrepContactKind.Meets => true,
        BrepContactKind.Separated => false,
        _ => throw new BrepContactUndeterminedException(index, contact.BoundaryDistance),
    };
}
