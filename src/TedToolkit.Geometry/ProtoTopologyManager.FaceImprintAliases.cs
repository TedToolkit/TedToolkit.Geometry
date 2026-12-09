// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts existing-edge reuse across definitions in topology/proto_topology/p2.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private readonly record struct SectionAliasSide(BrepEdgeId Edge, BrepFaceId Face, BrepFaceId? EdgeFace);

    private readonly record struct SectionAliasEdges(SectionAliasSide First, SectionAliasSide Second);

    private SectionAliasEdges? ReadSectionAlias(ProtoEdge section, SectionImprintPreparation preparation,
        CancellationToken cancellationToken)
    {
        // The current Boolean maps one final edge per operand. Reuse reciprocal edge/face
        // definitions only when both can keep their existing edge through the entire run.
        if (section.Start is not { } start || section.End is not { } end || start == end ||
            section.OtherCurves.Span is not [var alternate] ||
            section.PrimaryCurve.Definition is not { Sources: { } a } primary ||
            alternate.Definition is not { Sources: { } b } secondary ||
            !ReferenceEquals(a.First.Body, b.First.Body) || !ReferenceEquals(a.Second.Body, b.Second.Body) ||
            ReferenceEquals(a.First.Body, a.Second.Body) ||
            a.First.Witness.Edge.HasValue == a.Second.Witness.Edge.HasValue)
            return null;

        var tolerance = Math.Min(primary.Tolerance, secondary.Tolerance);
        var guide = section.PrimaryCurve;
        if (!ProvesAliasRun(guide, alternate, tolerance, cancellationToken) ||
            preparation.Materialize(a.First.Body) is not { } first ||
            preparation.Materialize(a.Second.Body) is not { } second)
            return null;

        if (ReadAliasSide(guide, a.First, primary.FirstTrim, alternate, b.First, secondary.FirstTrim, first, false) is not { } left ||
            ReadAliasSide(guide, a.Second, primary.SecondTrim, alternate, b.Second, secondary.SecondTrim, second, true) is not { } right)
            return null;
        return new(left, right);

        SectionAliasSide? ReadAliasSide(ProtoEdgeCurve curveA, ProtoBoundaryContact contactA, ICurve2d? trimA,
            ProtoEdgeCurve curveB, ProtoBoundaryContact contactB, ICurve2d? trimB, ProtoVertexImprint imprint, bool isSecond)
        {
            if (contactA.IsOnFace)
                return ReadExistingAliasSide(curveB, contactB, curveA, contactA, trimA, imprint, isSecond);
            return ReadExistingAliasSide(curveA, contactA, curveB, contactB, trimB, imprint, isSecond);
        }

        SectionAliasSide? ReadExistingAliasSide(ProtoEdgeCurve edgeCurve, ProtoBoundaryContact edgeContact,
            ProtoEdgeCurve faceCurve, ProtoBoundaryContact faceContact, ICurve2d? faceTrim, ProtoVertexImprint imprint, bool isSecond)
        {
            if (edgeContact.Witness.Edge is not { } original || edgeContact.Witness.EdgeParameter is not { } station ||
                !faceContact.IsOnFace || faceContact.Witness.Face is not { } face || faceTrim is not ICurve3d trace ||
                SelectSectionVertex(start, edgeCurve, !edgeCurve.IsReversed, edgeContact, isSecond, imprint) is not { } from ||
                SelectSectionVertex(end, edgeCurve, edgeCurve.IsReversed, edgeContact, isSecond, imprint) is not { } to ||
                from == to || SelectSectionVertex(start, faceCurve, !faceCurve.IsReversed, faceContact, isSecond, imprint) != from ||
                SelectSectionVertex(end, faceCurve, faceCurve.IsReversed, faceContact, isSecond, imprint) != to)
                return null;

            if (!faceCurve.Curve.TryBoundLiftGap(trace, faceContact.Body.GetFace(face).Surface, out var liftGap,
                    faceCurve.Interval, sufficientBound: tolerance, cancellationToken: cancellationToken) || liftGap > tolerance)
                return null;

            var body = imprint.Body;
            var pieces = imprint.EdgePieces.TryGetValue(original, out var children) ? children : [original];
            SectionAliasSide? result = null;
            foreach (var piece in pieces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var candidate = body.GetEdge(piece);
                var reversed = candidate.EndVertex == from && candidate.StartVertex == to;
                if (!candidate.Interval.Contains(station) ||
                    !reversed && (candidate.StartVertex != from || candidate.EndVertex != to) ||
                    !body.GetFaceEdgeIds(face).Contains(piece) ||
                    edgeContact.Witness.Face is { } edgeFace && !body.GetFaceEdgeIds(edgeFace).Contains(piece))
                    continue;

                var actual = new ProtoEdgeCurve(candidate.Curve, candidate.Interval, reversed);
                var limit = tolerance + candidate.Tolerance;
                if (!ProvesAliasRun(edgeCurve, actual, limit, cancellationToken) ||
                    !ProvesAliasRun(faceCurve, actual, limit, cancellationToken))
                    continue;
                if (result.HasValue)
                    return null;
                result = new(piece, face, edgeContact.Witness.Face);
            }
            return result;
        }
    }

    private static bool ProvesAliasRun(ProtoEdgeCurve first, ProtoEdgeCurve second, double tolerance,
        CancellationToken cancellationToken)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance) &&
              first.Interval.Length > 0 && second.Interval.Length > 0))
            return false;
        // Paired paths verify the full directed windows, including their endpoints,
        // without requiring the two section definitions to have the same parameters.
        return first.Curve.CanCertifyPairedPath(Direction(first), second.Curve, Direction(second), tolerance, cancellationToken);

        static (double Start, double End) Direction(ProtoEdgeCurve curve) => curve.IsReversed
            ? (curve.Interval.Max, curve.Interval.Min) : (curve.Interval.Min, curve.Interval.Max);
    }
}
