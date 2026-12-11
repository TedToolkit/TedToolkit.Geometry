// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exposes the explicit mitred turn for SolidCore #16897.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Rounds the four root edges of a rectangular boss with mitred turns.</summary>
    /// <param name="body">The original portable solid.</param>
    /// <param name="rounds">The four distinct source guides with one common positive radius.</param>
    /// <param name="rounded">The complete solid after strict geometry exchange.</param>
    /// <param name="roundFaces">The four new cylindrical faces in result record order.</param>
    /// <param name="cancellationToken">Cancels construction and proof.</param>
    /// <returns>True when the selected root can be rounded with four nonoverlapping mitred turns.</returns>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A guide identifier or radius is invalid.</exception>
    /// <exception cref="ArgumentException">The source record does not describe a valid B-rep.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryRoundMitredRectangularBossRoot(BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds,
        [NotNullWhen(true)] out BrepRecord? rounded, out ImmutableArray<BrepFaceId> roundFaces,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        rounded = null;
        roundFaces = [];
        if (rounds.Length != 4)
            return false;

        body.ValidateTopology(requireMatchingTrimParameters: true);
        foreach (var (edge, radius) in rounds)
            if ((uint)edge.Index >= (uint)body.Edges.Length || !(radius > 1e-12 && double.IsFinite(radius)))
                throw new ArgumentOutOfRangeException(nameof(rounds));

        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (!source.TryRoundMitredRectangularBossRoot(rounds, 1e-8, cancellationToken, out var candidate, out var made))
            return false;
        try
        {
            if (!TryValidatePostFootRoundRecord(candidate, cancellationToken, out rounded))
                return false;
            roundFaces = [.. made.OrderBy(face => face.Index)];
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            rounded = null;
            return false;
        }
    }
}
