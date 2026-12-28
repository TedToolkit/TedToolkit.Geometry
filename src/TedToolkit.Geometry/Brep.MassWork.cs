// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel.rs::CancelToken::with_fuel and WorkCounters::mass_turned_passes.

namespace TedToolkit.Geometry;

/// <summary>Counts the work of a mass integration and limits the number of permitted polls.</summary>
/// <remarks>Use a fresh counter for a separate measurement. Calls sharing a counter share both its
/// allowance and its totals. The counter records attempted work even if integration stops.</remarks>
public sealed class BrepMassWork
{
    private long _polls;
    private long _turnedPasses;

    /// <summary>Creates an unspent work allowance.</summary>
    /// <param name="pollLimit">The number of successful polls permitted before exhaustion.</param>
    /// <exception cref="ArgumentOutOfRangeException">The poll limit is negative.</exception>
    public BrepMassWork(long pollLimit = long.MaxValue)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(pollLimit);
        PollLimit = pollLimit;
    }

    /// <summary>Gets the caller's work allowance, shared by both passes.</summary>
    public long PollLimit { get; }

    /// <summary>Gets the number of integration polls, including the poll that stops the calculation.</summary>
    /// <remarks>A face visit, a polynomial Gauss span or an adaptive quadrature piece costs one poll.
    /// The area moment scan used to choose a turn is charged for its own integrations.</remarks>
    public long Polls => Interlocked.Read(ref _polls);

    /// <summary>Gets the number of attempted second passes, counted before copying the geometry.</summary>
    public long TurnedPasses => Interlocked.Read(ref _turnedPasses);

    internal void RecordTurnedPass() => Interlocked.Increment(ref _turnedPasses);

    internal void Poll(CancellationToken cancellationToken)
    {
        var spent = Interlocked.Increment(ref _polls);
        cancellationToken.ThrowIfCancellationRequested();
        if (spent > PollLimit)
            throw new BrepMassWorkLimitException(spent, PollLimit);
    }
}

/// <summary>A mass integration stopped because the caller's work allowance ran out.</summary>
public sealed class BrepMassWorkLimitException : InvalidOperationException
{
    internal BrepMassWorkLimitException(long polls, long pollLimit)
        : base($"Mass integration poll {polls} exceeded the work limit of {pollLimit}.")
    {
        Polls = polls;
        PollLimit = pollLimit;
    }

    /// <summary>Gets the poll number that stopped the operation.</summary>
    public long Polls { get; }

    /// <summary>Gets the original work allowance.</summary>
    public long PollLimit { get; }
}

public sealed partial class Brep
{
    private readonly record struct MassWorkScope(BrepMassWork? Counters, CancellationToken CancellationToken)
    {
        internal void Poll() => Counters?.Poll(CancellationToken);
    }
}
