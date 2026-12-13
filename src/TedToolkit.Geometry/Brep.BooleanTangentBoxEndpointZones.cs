// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts endpoint zone coverage after the bounded WR-510 cylinder/plane contact.

namespace TedToolkit.Geometry;

internal readonly record struct TangentBoxEndpoint(BrepVertexId BoxCorner, Point3d BoxPoint, Point3d CylinderPoint);

internal readonly record struct TangentBoxEndpointAuthority(bool CylinderFirst, TangentBoxEndpoint Bottom,
    TangentBoxEndpoint Top, double Contact, double Roundoff)
{
    internal double ContactReach => CoincidenceTolerance.GetReach(Contact, 0,
        Math.Max(Math.Max(Bottom.BoxPoint.MaximumMagnitude, Bottom.CylinderPoint.MaximumMagnitude),
            Math.Max(Top.BoxPoint.MaximumMagnitude, Top.CylinderPoint.MaximumMagnitude)), 0);
}

public sealed partial class Brep
{
    private Brep CoverTangentBoxEndpointZones(Brep first, Brep second, IReadOnlyList<BooleanEdgeMate> mates,
        TangentBoxEndpointAuthority authority, CancellationToken cancellationToken)
    {
        (Point3d Bottom, Point3d Top, double BottomGap, double TopGap)? owned = null;
        foreach (var mate in mates)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var left = first.GetEdge(mate.First);
            var right = second.GetEdge(mate.Second);
            if (left.StartVertex is not { } a || left.EndVertex is not { } b ||
                right.StartVertex is not { } c || right.EndVertex is not { } d)
                continue;
            if (mate.Reversed)
                (c, d) = (d, c);
            var bottom = authority.Bottom;
            var top = authority.Top;
            if ((authority.CylinderFirst ? c : a) == top.BoxCorner)
            {
                (a, b) = (b, a);
                (c, d) = (d, c);
            }

            if (!ReadOwner(a, c, bottom, out var start, out var startGap) ||
                !ReadOwner(b, d, top, out var end, out var endGap))
                continue;
            if (owned.HasValue)
                return this;
            owned = (start, end, startGap, endGap);
        }

        if (owned is not { } pair || FindUnchangedVertex(pair.Bottom) is not { } bottomId ||
            FindUnchangedVertex(pair.Top) is not { } topId || bottomId == topId)
            return this;
        if (WithinStoredZone(bottomId, pair.BottomGap) && WithinStoredZone(topId, pair.TopGap))
            return this;

        var full = CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        if (full.IsValid || !full.GeometryChecked || full.ToleranceGaps is not { UnmeasuredGapCount: 0 } gaps ||
            gaps.Issues.IsEmpty || full.Findings.Any(finding => finding.Severity != BrepValidationSeverity.Warning &&
                (finding.Severity != BrepValidationSeverity.Failure || finding.Kind != BrepValidationKind.ToleranceGap ||
                    finding.Entity != BrepTopologyEntity.Vertex ||
                    finding.Index != bottomId.Index && finding.Index != topId.Index)))
            return this;
        foreach (var issue in gaps.Issues)
            if (issue.Vertex != bottomId && issue.Vertex != topId)
                return this;

        // The shared generator keeps the first operand's point. Independently held
        // edge endpoints, face feet and UV trim lifts must fit the proved contact band.
        var candidate = CoverTangentEndpointZones(bottomId, topId, pair.BottomGap, pair.TopGap,
            authority.ContactReach, authority.Roundoff, cancellationToken);
        return candidate is not null && candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid
            ? candidate : this;

        bool ReadOwner(BrepVertexId leftId, BrepVertexId rightId, TangentBoxEndpoint station,
            out Point3d point, out double gap)
        {
            var leftPoint = first.GetVertex(leftId).Point;
            var rightPoint = second.GetVertex(rightId).Point;
            var boxId = authority.CylinderFirst ? rightId : leftId;
            var boxPoint = authority.CylinderFirst ? rightPoint : leftPoint;
            var cylinderPoint = authority.CylinderFirst ? leftPoint : rightPoint;
            point = leftPoint;
            gap = default;
            return boxId == station.BoxCorner && boxPoint == station.BoxPoint &&
                CurveGapQueries.TryBoundPointDistance(cylinderPoint, station.CylinderPoint, out var cylinderError) &&
                cylinderError <= authority.Roundoff &&
                CurveGapQueries.TryBoundPointDistance(boxPoint, cylinderPoint, out gap) && gap <= authority.ContactReach;
        }

        BrepVertexId? FindUnchangedVertex(Point3d point)
        {
            BrepVertexId? result = null;
            for (var i = 0; i < _vertices.Length; i++)
                if (_vertices[i].Point == point)
                {
                    if (result.HasValue)
                        return null;
                    result = new(i);
                }
            return result;
        }

        bool WithinStoredZone(BrepVertexId id, double reach)
        {
            var zone = GetVertex(id).Tolerance;
            if (zone == 0)
                zone = Tolerance;
            return ((RoundedInterval)reach).TightAdd(authority.Roundoff).TightAdd(authority.Roundoff).High <= zone / 2;
        }
    }
}
