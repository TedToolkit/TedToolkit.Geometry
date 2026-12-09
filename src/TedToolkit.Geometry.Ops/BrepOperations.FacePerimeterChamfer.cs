// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts issue_2401_refusal_sizes.rs and blend/fillet_executive/p3.rs::refuse_polygons_taken_whole.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Represents a complete perimeter chamfer that would consume its input face.</summary>
/// <param name="Face">The consumed face ID in the input record.</param>
/// <param name="Edge">The first selected input edge. Its stored tolerance sets the open-fit margin.</param>
/// <param name="EdgeMidpoint">The held midpoint of that input edge, in model units.</param>
/// <param name="FaceDepth">The maximum distance from a point of the original face to its nearest perimeter edge, in model units.</param>
/// <param name="RetrySetback">The positive common setback in model units verified to rebuild the chamfer,
/// or <see langword="null"/> when the open fit cannot be verified.</param>
public readonly record struct BrepChamferFaceConsumedRefusal(BrepFaceId Face, BrepEdgeId Edge, Coordinate3 EdgeMidpoint,
    double FaceDepth, double? RetrySetback);

public static partial class BrepOperations
{
    /// <summary>Chamfers all four perimeter edges of one face of a rectangular box with a common setback.</summary>
    /// <param name="body">The source solid, which remains unchanged.</param>
    /// <param name="face">The bounded rectangular face in the input record.</param>
    /// <param name="edges">The four distinct perimeter edge IDs in the input record.</param>
    /// <param name="setback">The distance along each incident support in model units. This is finite, positive and at most 1e6.</param>
    /// <param name="chamfered">The verified portable solid on success, otherwise <see langword="null"/>.</param>
    /// <param name="chamferFaces">The four bevel face IDs in the new record, in the order of <paramref name="edges"/>.
    /// This is empty on refusal.</param>
    /// <param name="refusal">The proved face-consuming event and its verified retry when available.
    /// This is <see langword="null"/> on success or when no face consumption is proved.</param>
    /// <param name="cancellationToken">Cancels the operation before processing, during verification or before publication.</param>
    /// <returns>True when a new solid passes full validation and strict portable round trip.</returns>
    /// <remarks>
    /// The operation accepts coordinate-aligned rectangular stock with affine planes and paired unit-clock line trims.
    /// The box extent normal to the selected face must exceed its in-plane depth. Source planes and their chart domains
    /// are retained, and surviving straight edges keep their authored spatial and trim clocks. Unsupported selections
    /// or curve and surface metadata may cause refusal.
    /// </remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentException">The source record is invalid or the edge IDs contain duplicates.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID, an edge ID or the setback is outside its supported range.</exception>
    /// <exception cref="NotSupportedException">The source record cannot be decoded.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryChamferBoxFacePerimeter(BrepRecord body, BrepFaceId face, ReadOnlySpan<BrepEdgeId> edges,
        double setback, [NotNullWhen(true)] out BrepRecord? chamfered, out ImmutableArray<BrepFaceId> chamferFaces,
        out BrepChamferFaceConsumedRefusal? refusal, CancellationToken cancellationToken = default)
    {
        chamfered = null;
        chamferFaces = [];
        refusal = null;
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        if (!(setback is > 0 and <= 1e6))
            throw new ArgumentOutOfRangeException(nameof(setback));
        BrepConverter.ValidateRecord(body);
        if ((uint)face.Index >= (uint)body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        var selected = new HashSet<BrepEdgeId>();
        foreach (var edge in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)edge.Index >= (uint)body.Edges.Length)
                throw new ArgumentOutOfRangeException(nameof(edges));
            if (!selected.Add(edge))
                throw new ArgumentException("Each edge may be chosen only once.", nameof(edges));
        }
        if (edges.Length != 4 || body.Faces.Any(item => item.Plane is null || item.SurfaceLabel is not null ||
                item.ProceduralBlend is not null || item.ScrewSweep is not null ||
                item.NativeScrewSweepProvenance is not null || item.Draft is not null) ||
            body.Edges.Any(item => item.Curve is not SegmentRecord || item.CurveLabel is not null || item.NativeCarrier is not null))
            return false;

        body.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (!source.TryChamferBoxFacePerimeter(face, edges, setback, cancellationToken, out var candidate, out var consumed))
        {
            if (consumed is { } fit)
            {
                var retry = fit.Retry is { } preview && WritePerimeterChamfer(preview, cancellationToken) is not null
                    ? fit.RetrySetback : null;
                cancellationToken.ThrowIfCancellationRequested();
                refusal = new(face, edges[0], new(fit.Midpoint.X, fit.Midpoint.Y, fit.Midpoint.Z), fit.Depth, retry);
            }
            return false;
        }

        var output = WritePerimeterChamfer(candidate, cancellationToken);
        if (output is null)
            return false;
        cancellationToken.ThrowIfCancellationRequested();
        chamfered = output;
        chamferFaces = [new(body.Faces.Length), new(body.Faces.Length + 1), new(body.Faces.Length + 2), new(body.Faces.Length + 3)];
        return true;
    }

    private static BrepRecord? WritePerimeterChamfer(Brep candidate, CancellationToken cancellationToken)
    {
        try
        {
            var record = BrepConverter.ToRecordWithRadialUses(candidate);
            BrepConverter.ValidateRecord(record);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var rebuilt = BrepConverter.ToKernel(record, validateTopology: true);
            return rebuilt.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ? record : null;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }
}
