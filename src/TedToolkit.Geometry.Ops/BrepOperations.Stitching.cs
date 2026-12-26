// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts gather, stitch, sew and open_edges in solidcore-ops/src/stitch.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A sewn B-rep record and its remaining open topology.</summary>
/// <param name="Body">The sewn and oriented body.</param>
/// <param name="IsClosed">Whether the result is a closed manifold solid.</param>
/// <param name="OpenEdges">Edges with one face occurrence, in the returned record's edge order.</param>
public sealed record BrepSewResult(BrepRecord Body, bool IsClosed, ImmutableArray<BrepEdgeId> OpenEdges);

public static partial class BrepOperations
{
    /// <summary>Gathers records into a single body while retaining separate topology between the inputs.</summary>
    /// <param name="records">Records in assembly order. Distinct record instances are taken once each.</param>
    /// <exception cref="ArgumentException">The assembled body would have no faces.</exception>
    public static BrepRecord Gather(ReadOnlySpan<BrepRecord> records) => BrepConverter.ToRecordWithRadialUses(ReadAssembly(records));

    /// <summary>Sews the eligible boundaries of one body and reports the remaining open edges.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="tolerance">The finite positive stitch distance in model units.</param>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">Gluing would open material or leave a new edge used by more than two faces.</exception>
    public static BrepSewResult Stitch(BrepRecord record, double tolerance) => WriteSewn(BrepConverter.ToKernel(record), tolerance);

    /// <summary>Sews and orients a portable body and certifies the gap at each closure.</summary>
    /// <param name="record">The input body.</param>
    /// <param name="modelTolerance">The positive finite body tolerance in model units.</param>
    /// <param name="cancellationToken">Cancels sewing or a gap proof.</param>
    /// <exception cref="NotSupportedException">A closed gap has no finite certificate.</exception>
    /// <seealso cref="BrepStitcher.StitchAndOrientWithReport(Brep,double,CancellationToken)"/>
    public static (BrepRecord Body, ImmutableArray<BrepStitchClosure> Closures) StitchAndOrientWithReport(BrepRecord record,
        double modelTolerance = 1e-5, CancellationToken cancellationToken = default)
    {
        var result = BrepStitcher.StitchAndOrientWithReport(BrepConverter.ToKernel(record), modelTolerance, cancellationToken);
        return (BrepConverter.ToRecordWithRadialUses(result.Body), result.Closures);
    }

    /// <summary>Offsets selected faces and sews coincident offset edges.</summary>
    /// <param name="record">The input body whose face order supplies the IDs.</param>
    /// <param name="faces">Distinct face IDs in desired output order.</param>
    /// <param name="distance">The signed model-space offset. Zero copies the selected faces.</param>
    /// <param name="tolerance">The finite positive stitch distance.</param>
    /// <returns>The offset body, closure status and remaining open edge IDs.</returns>
    /// <seealso cref="Brep.OffsetSurfaces"/>
    public static BrepSewResult OffsetSurfaces(BrepRecord record, ReadOnlySpan<BrepFaceId> faces, double distance, double tolerance)
    {
        var (body, closed) = BrepConverter.ToKernel(record).OffsetSurfaces(faces, distance, tolerance);
        return new(BrepConverter.ToRecordWithRadialUses(body), closed, ReadOpenEdges(body));
    }

    /// <summary>Gathers distinct recorded bodies and sews their eligible boundaries.</summary>
    /// <param name="records">The input records in assembly order.</param>
    /// <param name="tolerance">The finite positive stitch distance in model units.</param>
    /// <exception cref="ArgumentException">The assembled body would have no faces.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">Gluing would open material or leave a new edge used by more than two faces.</exception>
    public static BrepSewResult Sew(ReadOnlySpan<BrepRecord> records, double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        return WriteSewn(ReadAssembly(records), tolerance);
    }

    /// <summary>Sews a portable body at an explicit maximum pairing distance.</summary>
    /// <param name="record">The portable body.</param>
    /// <param name="tolerance">The finite positive maximum pairing distance in model units.</param>
    /// <returns>The sewn record and the remaining open topology.</returns>
    /// <inheritdoc cref="BrepStitcher.StitchAtRequestedTolerance" path="/remarks|/exception"/>
    public static BrepSewResult StitchAtRequestedTolerance(BrepRecord record, double tolerance) =>
        WriteSewn(BrepConverter.ToKernel(record), tolerance, strictTolerance: true);

    /// <summary>Gathers distinct recorded bodies and sews their eligible boundaries at an explicit maximum pairing distance.</summary>
    /// <param name="records">The input records in assembly order.</param>
    /// <param name="tolerance">The finite positive maximum pairing distance in model units.</param>
    /// <returns>The sewn record and the remaining open topology.</returns>
    /// <exception cref="ArgumentException">The assembled body would have no faces.</exception>
    /// <inheritdoc cref="BrepStitcher.StitchAtRequestedTolerance" path="/remarks|/exception"/>
    public static BrepSewResult StitchAtRequestedTolerance(ReadOnlySpan<BrepRecord> records, double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        return WriteSewn(ReadAssembly(records), tolerance, strictTolerance: true);
    }

    /// <summary>Returns the record edge IDs occurring once in its face loops, in ascending order.</summary>
    /// <param name="record">The portable body.</param>
    public static ImmutableArray<BrepEdgeId> GetOpenEdges(BrepRecord record) => ReadOpenEdges(BrepConverter.ToKernel(record));

    private static Brep ReadAssembly(ReadOnlySpan<BrepRecord> records)
    {
        var seen = new HashSet<BrepRecord>(ReferenceEqualityComparer.Instance);
        var bodies = new List<Brep>(records.Length);
        foreach (var record in records)
        {
            ArgumentNullException.ThrowIfNull(record);
            if (seen.Add(record))
                bodies.Add(BrepConverter.ToKernel(record));
        }
        return BrepStitcher.Gather(bodies.ToArray());
    }

    private static BrepSewResult WriteSewn(Brep body, double tolerance, bool strictTolerance = false)
    {
        var (sewn, closed) = strictTolerance ? BrepStitcher.StitchAtRequestedTolerance(body, tolerance) :
            BrepStitcher.StitchAtTolerance(body, tolerance);
        return new(BrepConverter.ToRecordWithRadialUses(sewn), closed, ReadOpenEdges(sewn));
    }

    private static ImmutableArray<BrepEdgeId> ReadOpenEdges(Brep body)
    {
        var edges = ImmutableArray.CreateBuilder<BrepEdgeId>();
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (body.IsLaminaEdge(id))
                edges.Add(id);
        }
        return edges.ToImmutable();
    }
}
