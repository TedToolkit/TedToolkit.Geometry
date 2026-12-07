// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the indexed worker phases and failure propagation in solidcore/src/hlr.rs.

using System.Runtime.ExceptionServices;

namespace TedToolkit.Geometry;

internal readonly record struct OrthographicWorkers(int? MaximumWorkers, TaskScheduler? Scheduler)
{
    internal TOutput[] Map<TInput, TOutput>(ReadOnlySpan<TInput> input, int grain,
        Func<int, TInput, CancellationToken, TOutput> work, CancellationToken cancellationToken)
    {
        var output = new TOutput[input.Length];
        var participants = Participants(input.Length, grain);
        if (participants < 2)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var i = 0; i < input.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                output[i] = work(i, input[i], cancellationToken);
            }
            return output;
        }

        // A caller can supply a stack-backed span. Workers need a stable snapshot.
        var items = input.ToArray();
        RunParallel(items.Length, participants, (i, token) => output[i] = work(i, items[i], token), cancellationToken);
        return output;
    }

    internal T[] Map<T>(int count, int grain, Func<int, CancellationToken, T> work, CancellationToken cancellationToken)
    {
        var output = new T[count];
        For(count, grain, (i, token) => output[i] = work(i, token), cancellationToken);
        return output;
    }

    internal void For(int count, int grain, Action<int, CancellationToken> work, CancellationToken cancellationToken)
    {
        var participants = Participants(count, grain);
        if (participants >= 2)
        {
            RunParallel(count, participants, work, cancellationToken);
            return;
        }
        cancellationToken.ThrowIfCancellationRequested();
        for (var i = 0; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            work(i, cancellationToken);
        }
    }

    private int Participants(int count, int grain)
    {
        var automatic = MaximumWorkers == 0;
        var limit = automatic ? Environment.ProcessorCount : MaximumWorkers ?? 1;
        return Math.Min(Math.Min(Math.Min(limit, 64), Scheduler?.MaximumConcurrencyLevel ?? int.MaxValue),
            automatic ? count / grain : count);
    }

    private void RunParallel(int count, int participants, Action<int, CancellationToken> work, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        using var stop = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        var options = new ParallelOptions
        {
            CancellationToken = stop.Token,
            MaxDegreeOfParallelism = participants,
            TaskScheduler = Scheduler ?? TaskScheduler.Default,
        };
        ExceptionDispatchInfo? failure = null;
        try
        {
            Parallel.For(0, count, options, (index, state) =>
            {
                if (state.ShouldExitCurrentIteration || stop.IsCancellationRequested)
                    return;
                try
                {
                    work(index, stop.Token);
                }
                catch (Exception error)
                {
                    if (Interlocked.CompareExchange(ref failure, ExceptionDispatchInfo.Capture(error), null) is null)
                        stop.Cancel();
                }
            });
        }
        catch (OperationCanceledException) when (stop.IsCancellationRequested)
        {
            cancellationToken.ThrowIfCancellationRequested();
            failure?.Throw();
            throw;
        }
        cancellationToken.ThrowIfCancellationRequested();
        failure?.Throw();
    }
}
