// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic branch of resolve_proto_vertex and can_combine_vertex_definitions_within
// in topology/proto_topology/p2.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private static int[]? ResolveLinearVertexDefinitions(ReadOnlySpan<ProtoVertexDefinition> definitions)
    {
        if (definitions.Length < 2)
            return null;

        var retained = new int[definitions.Length];
        for (var i = 0; i < retained.Length; i++)
            retained[i] = i;
        for (var i = 0; i < definitions.Length - 1; i++)
        {
            if (retained[i] != i)
                continue;
            for (var j = i + 1; j < definitions.Length; j++)
            {
                if (retained[j] != j)
                    continue;
                var discarded = ReadReplaceableDefinition(definitions[i], definitions[j]);
                if (discarded == 1)
                {
                    retained[i] = j;
                    break;
                }
                if (discarded == 2)
                    retained[j] = i;
            }
        }
        for (var i = 0; i < retained.Length; i++)
        {
            var kept = retained[i];
            while (kept != retained[kept])
                kept = retained[kept];
            retained[i] = kept;
        }
        return retained;
    }

    private static int ReadReplaceableDefinition(ProtoVertexDefinition a, ProtoVertexDefinition b)
    {
        if (a.First is not { } leftA || a.Second is not { } rightA ||
            b.First is not { } leftB || b.Second is not { } rightB ||
            !CanResolve(leftA) || !CanResolve(rightA) || !CanResolve(leftB) || !CanResolve(rightB) ||
            !AreRelated(leftA, leftB) || !AreRelated(rightA, rightB) ||
            a.Position.OffsetFrom(b.Position).Length > a.Tolerance + b.Tolerance)
            return 0;

        var leftDimA = ReadDimension(leftA);
        var rightDimA = ReadDimension(rightA);
        var leftDimB = ReadDimension(leftB);
        var rightDimB = ReadDimension(rightB);
        if (leftDimA <= leftDimB && rightDimA <= rightDimB && (leftDimA < leftDimB || rightDimA < rightDimB))
            return 2;
        if (leftDimB <= leftDimA && rightDimB <= rightDimA && (leftDimB < leftDimA || rightDimB < rightDimA))
            return 1;

        if (leftDimA == 0 && leftA.HasSameEntity(leftB) || rightDimA == 0 && rightA.HasSameEntity(rightB) ||
            leftA.HasSameEntity(leftB) && rightA.HasSameEntity(rightB))
            return leftA.Witness.Point.OffsetFrom(rightA.Witness.Point).Length >
                leftB.Witness.Point.OffsetFrom(rightB.Witness.Point).Length ? 1 : 2;
        return 0;
    }

    private static bool CanResolve(ProtoBoundaryContact source) =>
        !source.KeepImprintStation && !source.RunsAlongSeam && IsExactlyPlaced(source);
}
