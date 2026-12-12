// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar branch in heal/stitch/p2.rs, topology/edge.rs, and query/edge.rs.

using static TedToolkit.Geometry.BrepStitcher;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct SweepPlanarFrame(Vector3d Normal, Vector3d Binormal);

    private static void GlueBoxSweepEdges(Brep split, SweepBoundaryWalk boundary, SweepJoinChoices choices,
        BrepVertexId[] vertices, int[] sourceIdentities, bool[] carrierForward, double tolerance,
        CancellationToken cancellationToken)
    {
        var normals = new Vector3d[split._faces.Length];
        for (var index = 0; index < normals.Length; index++)
        {
            if (!TryGetPrismPlane(split._faces[index], out var plane, out _))
                throw new InvalidOperationException("A boxed sweep requires a planar face support.");
            normals[index] = plane.ZAxis;
        }

        GlueSweepEdgesInVertexOrder(vertices, boundary.ReadVertexEdges, () => boundary.EdgeCount, Glue, cancellationToken);

        SweepGlueResult Glue(BrepVertexId vertex, BrepEdgeId first, BrepEdgeId second, Func<IEnumerable<BrepEdgeId>> readRemaining)
        {
            if (OtherVertex(first, vertex) != OtherVertex(second, vertex) || !OnSameLine(first, second))
                return SweepGlueResult.Skipped;

            if (boundary.ReadEdgeUses(first).Length == 2 && boundary.ReadEdgeUses(second).Length == 2 &&
                Crosses(first, second, readRemaining().Where(other => other != first && other != second &&
                    boundary.ReadEdgeUses(other).Length == 2 && OtherVertex(other, vertex) == OtherVertex(first, vertex) &&
                    OnSameLine(first, other))))
                return SweepGlueResult.Skipped;

            var keepFirst = choices.KeepFirst(new(SweepEntityKind.Edge, sourceIdentities[first.Index]),
                new(SweepEntityKind.Edge, sourceIdentities[second.Index]));
            var (keep, donor) = keepFirst ? (first, second) : (second, first);
            var opposite = CarrierTangent(keep).Dot(CarrierTangent(donor)) < 0;
            boundary.GlueEdges(keep, donor, opposite, (_, coedge) => FindSector(keep, donor, coedge), _ => false);
            return keepFirst ? SweepGlueResult.KeptFirst : SweepGlueResult.KeptSecond;
        }

        BrepVertexId OtherVertex(BrepEdgeId edge, BrepVertexId vertex)
        {
            var (start, end) = boundary.ReadEdgeEnds(edge);
            return start == vertex ? end : start;
        }

        bool OnSameLine(BrepEdgeId first, BrepEdgeId second)
        {
            var a = split.GetEdge(first);
            var b = split.GetEdge(second);
            var zone = Math.Max(tolerance, a.Tolerance + b.Tolerance);
            var point = a.Curve.Evaluate(a.Interval.Midpoint);
            return b.Curve.DropPoint(point, new(CurvePointQuery.Closest, zone, InitialParameter: b.Interval.Midpoint),
                b.Interval).Solution is { Distance: var distance } && distance <= zone;
        }

        Vector3d CarrierTangent(BrepEdgeId id)
        {
            var edge = split.GetEdge(id);
            var tangent = edge.Curve.EvaluateJet(edge.Interval.Midpoint, SplineKnotSide.Right).FirstDerivative;
            return carrierForward[id.Index] ? tangent : tangent.Scale(-1);
        }

        SweepPlanarFrame ReadFrame(BrepEdgeId edge, int coedge)
        {
            var side = boundary.ReadFaceUse(coedge);
            var normal = side.IsReversed ? normals[side.Face.Index].Scale(-1) : normals[side.Face.Index];
            var tangent = CarrierTangent(edge);
            if (!boundary.IsSame(coedge))
                tangent = tangent.Scale(-1);
            var binormal = normal.Cross(tangent);
            if (!binormal.TryNormalizeDirection(out var inward))
                throw new InvalidOperationException("The planar coedge must supply an inward binormal.");
            return new(normal, inward);
        }

        bool Crosses(BrepEdgeId first, BrepEdgeId second, IEnumerable<BrepEdgeId> nearby)
        {
            var others = nearby.ToArray();
            if (others.Length < 2)
                return false;
            var faces = new HashSet<BrepFaceId>();
            foreach (var edge in new[] { first, second }.Concat(others))
                if (!faces.Add(boundary.ReadFaceUse(boundary.ReadEdgeUses(edge)[0]).Face))
                    return false;

            if (!CarrierTangent(first).TryNormalizeDirection(out var axis))
                throw new InvalidOperationException("The planar edge must supply its carrier axis.");
            var binormal = ReadFrame(first, boundary.ReadEdgeUses(first)[0]).Binormal;
            var side = axis.Cross(binormal);
            var angle = ReadAngle(second);
            var inside = false;
            var outside = false;
            foreach (var edge in others)
            {
                var value = ReadAngle(edge);
                inside |= value > 0 && value < angle;
                outside |= value > angle;
            }
            return inside && outside;

            double ReadAngle(BrepEdgeId edge)
            {
                var inward = ReadFrame(edge, boundary.ReadEdgeUses(edge)[0]).Binormal;
                var at = Math.Atan2(inward.Dot(side), inward.Dot(binormal));
                return at < 0 ? at + Math.Tau : at;
            }
        }

        int? FindSector(BrepEdgeId keep, BrepEdgeId donor, int donorUse)
        {
            // Straight carriers on planar supports give constant binormals. At all ten
            // native stations the at-edge outcome is identical, then the late all-planes
            // branch reads coincidence or the exact angular classification.
            var uses = boundary.ReadEdgeUses(keep);
            var lamina = uses.Length == 2;
            var third = ReadFrame(donor, donorUse);
            var primarySame = boundary.IsSame(uses[0]);
            foreach (var atEdge in new[] { true, false })
            {
                for (var i = 0; i < uses.Length; i++)
                {
                    if (!boundary.IsSame(uses[i]))
                        continue;
                    var radial = (i + (primarySame ? uses.Length - 1 : 1)) % uses.Length;
                    var first = ReadFrame(keep, uses[i]);
                    var other = ReadFrame(keep, uses[radial]);
                    var angles = new SectorAngles(first.Binormal.AngleTo(other.Binormal), first.Binormal.AngleTo(third.Binormal),
                        other.Binormal.AngleTo(third.Binormal));
                    if (atEdge && angles.NeedsMoreSteps)
                    {
                        if (lamina && angles.FirstToCandidate > StepAngle)
                            return uses[i];
                        break;
                    }
                    const double planarCoincidence = Math.PI / 180000;
                    if (!atEdge && Math.Min(angles.FirstToCandidate, angles.SecondToCandidate) < planarCoincidence)
                    {
                        if (angles.OnFirst(CoincidentAngle))
                            return uses[first.Normal.Dot(third.Normal) < 0 ? i ^ 1 : i];
                        if (angles.OnSecond(CoincidentAngle))
                            return uses[other.Normal.Dot(third.Normal) < 0 ? radial ^ 1 : radial];
                    }
                    if (lamina || IsDirectionInsideSector(third.Binormal, first.Binormal, first.Normal, other.Binormal))
                        return uses[i];
                }
            }
            return null;
        }
    }
}
