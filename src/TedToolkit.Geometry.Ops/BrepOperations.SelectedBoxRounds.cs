// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the parallel rectangular edge case of solidcore-ops/src/blend/exact_round.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    private const double BoxRoundAngularTolerance = 1e-10;

    /// <summary>Rounds two to four parallel edges of a sharp rectangular solid with square-ended cylindrical faces.</summary>
    /// <param name="body">The input B-rep record, which the operation leaves intact.</param>
    /// <param name="rounds">Distinct input edge IDs for bare line segments and their finite constant radii in model units, each greater than 1e-12.</param>
    /// <param name="rounded">The result with explicit radial uses on success, or <see langword="null"/> on refusal.</param>
    /// <param name="roundFaces">The new cylindrical face IDs in selection order, or an empty array on refusal.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for support recognition and trimming.</param>
    /// <returns>True when the selected rounds fit and every resulting round face can be matched to its input edge.</returns>
    /// <remarks>Each radius must exceed <paramref name="tolerance"/>. Shared supports must keep more than that
    /// tolerance in width after both rounds. On a certified axis-aligned square bar, four equal rounds that consume
    /// all four side supports exactly can join directly into a rod.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A selected edge ID, radius, or the tolerance is outside its admitted range.</exception>
    /// <exception cref="ArgumentException">The record fails geometry or topology validation.</exception>
    /// <exception cref="NotSupportedException">A record curve has an unsupported representation.</exception>
    public static bool TryRoundSelectedBoxEdges(BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds,
        [NotNullWhen(true)] out BrepRecord? rounded, out ImmutableArray<BrepFaceId> roundFaces, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        body.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(body);
        rounded = null;
        roundFaces = [];
        if (rounds.Length is < 2 or > 4)
            return false;

        Span<int> faceForSelection = stackalloc int[rounds.Length];
        if (!TryBuildParallelBoxRounds(body, source, rounds, faceForSelection, out var result, tolerance, out _))
            return false;

        var faces = ImmutableArray.CreateBuilder<BrepFaceId>(rounds.Length);
        foreach (var index in faceForSelection)
            faces.Add(new(index));

        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        rounded = record;
        roundFaces = faces.MoveToImmutable();
        return true;
    }

    private static bool TryBuildParallelBoxRounds(BrepRecord body, Brep source, ReadOnlySpan<BrepEdgeRound> rounds,
        Span<int> faceForSelection, [NotNullWhen(true)] out Brep? result, double tolerance, out BrepRoundTooSmallRefusal? refusal,
        CancellationToken? resolutionCancellation = null)
    {
        result = null;
        refusal = null;
        Span<BoxRoundEdge> edges = stackalloc BoxRoundEdge[rounds.Length];
        if (!TryReadBoxRoundEdges(body, source, rounds, edges))
            return false;

        var axis = edges[0].Direction;
        foreach (var edge in edges[1..])
            if (!(axis.Cross(edge.Direction).Length <= BoxRoundAngularTolerance))
                return false;

        Brep? built;
        var accepted = resolutionCancellation is { } token
            ? ExactRoundBuilder.TryRoundSelectedBoxEdges(source, rounds, out built, out refusal, tolerance, token)
            : ExactRoundBuilder.TryRoundEdges(source, rounds, out built, tolerance);
        if (!accepted || built is null || !TryMatchBoxRoundCylinders(built, rounds, edges, faceForSelection, tolerance, axis))
            return false;

        result = built;
        return true;
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundMitredBoxSelection(BrepRecord body,
        Brep source, ReadOnlySpan<BrepEdgeRound> rounds, double tolerance, CancellationToken token,
        out BrepRoundTooSmallRefusal? refusal)
    {
        refusal = null;
        Span<BoxRoundEdge> edges = stackalloc BoxRoundEdge[rounds.Length];
        if (!TryReadBoxRoundEdges(body, source, rounds, edges) ||
            rounds.Length == 2 && (rounds[0].Radius != rounds[1].Radius ||
                !edges[1].HasEndpoint(edges[0].Start) && !edges[1].HasEndpoint(edges[0].End)))
            return null;

        Span<int> faceForSelection = stackalloc int[rounds.Length];
        if (!ExactRoundBuilder.TryRoundSelectedBoxEdges(source, rounds, out var result, out refusal, tolerance, token) ||
            !TryMatchBoxRoundCylinders(result, rounds, edges, faceForSelection, tolerance))
            return null;

        body.ValidateTopology(requireMatchingTrimParameters: true);
        if (!TryValidatePostFootRoundRecord(result, token, out var record))
            return null;
        var made = ImmutableArray.CreateBuilder<BrepFaceId>();
        for (var i = 0; i < record.Faces.Length; i++)
            if (record.Faces[i].SurfaceLabel is CylinderSurfaceRecord or BallPatchSurfaceRecord)
                made.Add(new(i));
        return made.Count == rounds.Length + (rounds.Length == 11 ? 6 : 0) ? (record, made.ToImmutable()) : null;
    }

    private static bool TryReadBoxRoundEdges(BrepRecord body, Brep source, ReadOnlySpan<BrepEdgeRound> rounds,
        Span<BoxRoundEdge> edges)
    {
        foreach (var (edge, radius) in rounds)
        {
            if ((uint)edge.Index >= (uint)source.Edges.Length || !(radius > 1e-12 && double.IsFinite(radius)))
                throw new ArgumentOutOfRangeException(nameof(rounds));
        }

        for (var i = 0; i < rounds.Length; i++)
        {
            if (body.Edges[rounds[i].Edge.Index] is not { Curve: SegmentRecord, CurveLabel: null })
                return false;
            for (var previous = 0; previous < i; previous++)
            {
                if (rounds[previous].Edge == rounds[i].Edge)
                    return false;
            }

            var edge = source.GetEdge(rounds[i].Edge);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                return false;

            var startPoint = source.GetVertex(start).Point;
            var endPoint = source.GetVertex(end).Point;
            if (!endPoint.OffsetFrom(startPoint).TryNormalizeDirection(out var direction))
                return false;
            edges[i] = new(start, end, startPoint, endPoint, direction);
        }

        return true;
    }

    private static bool TryMatchBoxRoundCylinders(Brep result, ReadOnlySpan<BrepEdgeRound> rounds,
        ReadOnlySpan<BoxRoundEdge> edges, Span<int> faceForSelection, double tolerance, Vector3d? commonAxis = null)
    {
        faceForSelection.Fill(-1);
        for (var i = 0; i < result.Faces.Length; i++)
        {
            if (result.Faces[i].SurfaceLabel is not CylinderFaceLabel cylinder)
                continue;

            var frame = cylinder.Frame;
            // The two radial axes of the quarter cylinder point out toward the removed box corner.
            // The corner line distinguishes opposite round faces that share the same cylinder axis.
            var cornerOffset = frame.XAxis.Add(frame.YAxis).Scale(cylinder.Radius);
            var match = -1;
            for (var j = 0; j < rounds.Length; j++)
            {
                var edge = edges[j];
                if (cylinder.Radius != rounds[j].Radius ||
                    !(frame.ZAxis.Cross(commonAxis ?? edge.Direction).Length <= BoxRoundAngularTolerance) ||
                    !OnCornerLine(edge.StartPoint, frame, cornerOffset, tolerance) ||
                    !OnCornerLine(edge.EndPoint, frame, cornerOffset, tolerance))
                    continue;
                if (match >= 0)
                    return false;
                match = j;
            }
            if (match < 0 || faceForSelection[match] >= 0)
                return false;
            faceForSelection[match] = i;
        }

        return !faceForSelection.Contains(-1);

        static bool OnCornerLine(Point3d point, Frame3d frame, Vector3d cornerOffset, double tolerance) =>
            frame.Origin.OffsetFrom(point).Add(cornerOffset).Cross(frame.ZAxis).Length <= tolerance;
    }

    private readonly record struct BoxRoundEdge(BrepVertexId Start, BrepVertexId End, Point3d StartPoint,
        Point3d EndPoint, Vector3d Direction)
    {
        public bool HasEndpoint(BrepVertexId vertex) => Start == vertex || End == vertex;
    }
}
