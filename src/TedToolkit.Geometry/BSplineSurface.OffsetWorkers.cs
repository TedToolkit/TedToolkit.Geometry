// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts each_beside and REGULARITY_RUN in SolidCore's offset/construction/sheets.rs.

using System.Runtime.ExceptionServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    // Keep only a bounded group of prepared patch forms alive while the ordered proof consumes them.
    private const int OffsetPreparationBatchSize = 64;

    private readonly record struct OffsetWorkResult<T>(T Value, ExceptionDispatchInfo? Failure)
    {
        internal T Read()
        {
            Failure?.Throw();
            return Value;
        }
    }

    private static OffsetWorkResult<T>[] MapOffsetWork<T>(int count, bool parallel, Func<int, T> work,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var results = new OffsetWorkResult<T>[count];
        var participants = Math.Min(Math.Min(Environment.ProcessorCount, 64), count);
        if (parallel && participants >= 2)
        {
            var options = new ParallelOptions { MaxDegreeOfParallelism = participants, CancellationToken = cancellationToken };
            Parallel.For(0, count, options, ReadItem);
        }
        else
            for (var i = 0; i < count; i++)
                ReadItem(i);
        cancellationToken.ThrowIfCancellationRequested();
        return results;

        void ReadItem(int index)
        {
            cancellationToken.ThrowIfCancellationRequested();
            try
            {
                results[index] = new(work(index), null);
            }
            catch (Exception error) when (error is not (OperationCanceledException or OutOfMemoryException))
            {
                // The consumer visits the results in input order, including a failed item.
                // Work on a later item cannot change which failure is observed first.
                results[index] = new(default!, ExceptionDispatchInfo.Capture(error));
            }
        }
    }

    private static void ForOffsetWork(int count, bool parallel, Action<int> work, CancellationToken cancellationToken)
    {
        var results = MapOffsetWork(count, parallel, i =>
        {
            work(i);
            return true;
        }, cancellationToken);
        foreach (var result in results)
            result.Read();
    }
}
