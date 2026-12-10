// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the coincident bottom diameter at the two held circular-rim stations.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal readonly record struct HeldTangentBaseRimEndpoint(ProtoBoundaryContact RimContact, BSplineSurface CapForm,
    double SectionParameter, double RimClockReach, Point3d BoxPoint, double LiftReach, double Roundoff);

internal sealed partial class ProtoTopologyManager
{
    private static bool TryHoldTangentBaseDiameter(TangentBoxEdit baseArc, Brep cylinder, Brep box,
        BrepEdgeId rim, TangentBoxStation near, Point3d opposite, double inset, double rimClockReach,
        double roundoff, double tolerance, CancellationToken cancellationToken, IReadOnlyList<PreparedFacePair> pairs,
        out TangentBoxEdit? edit, out TangentBoxEdit? sideEdit)
    {
        edit = sideEdit = null;
        var pair = baseArc.Pair;
        var cylinderFirst = ReferenceEquals(pair.First.Body, cylinder);
        var cylinderCap = cylinderFirst ? pair.First.Face : pair.Second.Face;
        if (!ReferenceEquals(cylinderFirst ? pair.Second.Body : pair.First.Body, box) ||
            (cylinderFirst ? pair.Second.Face : pair.First.Face) != near.Cap ||
            baseArc.Remaining is not { Pieces: [var canonical] } oppositeArc ||
            !oppositeArc.Contacts.TryGetValue(canonical.End, out var oppositeContact) ||
            CylinderSide(oppositeContact.Sources).Witness is not { Edge: { } oppositeRim, EdgeParameter: { } oppositeClock } ||
            oppositeRim != rim || !Meets(oppositeContact.Guide, opposite, roundoff) ||
            !ReadSingleFaceUse(cylinder, cylinderCap, rim, out var rimUse))
            return false;

        var cap = cylinder.GetFace(cylinderCap);
        var capPlane = cap.Plane ?? cylinder.TryReadBooleanCylinderCapPlane(cylinderCap, tolerance, cancellationToken);
        if (capPlane is null)
            return false;
        var nearBox = box.GetVertex(near.Corner).Point;

        var sides = box.GetFaceEdgeIds(near.Cap).ToArray().Where(id =>
        {
            var edge = box.GetEdge(id);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end)
                return false;
            return start == near.Corner && Meets(box.GetVertex(end).Point, opposite, roundoff) ||
                end == near.Corner && Meets(box.GetVertex(start).Point, opposite, roundoff);
        }).ToArray();
        if (sides is not [var boxRim])
            return false;
        var boxEdge = box.GetEdge(boxRim);
        var range = boxEdge.Interval;
        var capUv = cylinder.GetLoop(cap.Loops[rimUse.LoopIndex]).GetTrim(rimUse.TrimIndex).ParameterCurve;
        var rimRange = cylinder.GetEdge(rim).Interval;
        if (!rimRange.HasSameBounds(capUv.DomainStart, capUv.DomainEnd) ||
            !rimRange.Contains(near.WallUv.X) || !rimRange.Contains(oppositeClock) ||
            !TryReadAffine(boxEdge.Curve, range, out var authoredLine))
            return false;

        var nearUv = capUv.Evaluate(near.WallUv.X);
        var farUv = capUv.Evaluate(oppositeClock);
        if (nearUv.Z != 0 || farUv.Z != 0 ||
            !Meets(capPlane.Evaluate(nearUv.X, nearUv.Y), near.Point, roundoff) ||
            !Meets(capPlane.Evaluate(farUv.X, farUv.Y), opposite, roundoff))
            return false;

        var farVertex = boxEdge.StartVertex == near.Corner ? boxEdge.EndVertex : boxEdge.StartVertex;
        if (farVertex is not { } farCorner || BoxSide(oppositeContact.Sources).Witness.Vertex != farCorner)
            return false;
        if (!StageDiameter(pair, near.Cap, coincident: true, baseArc.Index, out edit, out var needsCompanion))
            return false;
        if (!needsCompanion)
            return true;

        // The neighboring box face can publish a transverse copy of the same original edge.
        // At nominal contact its raw cap endpoint is interior and would become an isolated
        // vertex on the held section. Rebind the same original edge at both radial uses.
        if (box.GetRadialEdgeUses(boxRim) is not [var a, var b] || (a.Face == near.Cap) == (b.Face == near.Cap))
            return false;
        var boxSide = a.Face == near.Cap ? b.Face : a.Face;
        var sidePairs = pairs.Where(candidate =>
            candidate.First == (cylinderFirst ? (cylinder, cylinderCap) : (box, boxSide)) &&
            candidate.Second == (cylinderFirst ? (box, boxSide) : (cylinder, cylinderCap))).ToArray();
        return sidePairs is [var sidePair] &&
            StageDiameter(sidePair, boxSide, coincident: false, excludedIndex: -1, out sideEdit, out _);

        bool StageDiameter(PreparedFacePair target, BrepFaceId boxFace, bool coincident, int excludedIndex,
            out TangentBoxEdit? staged, out bool spendsRoundoff)
        {
            staged = null;
            spendsRoundoff = false;
            var boxSurface = box.GetFace(boxFace);
            if (boxSurface.Plane is not { } sidePlane || !ReadSingleFaceUse(box, boxFace, boxRim, out var use))
                return false;
            var sourceTrim = box.GetLoop(boxSurface.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            if (!range.HasSameBounds(sourceTrim.DomainStart, sourceTrim.DomainEnd) ||
                !TryReadAffine(sourceTrim, range, out var authoredBoxTrim))
                return false;

            for (var i = 0; i < target.Sections.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (section, isCoincident) = target.Sections[i];
                if (isCoincident != coincident || section.Conic.HasValue || section.Pieces is not [var piece] ||
                    BoxSide(piece.Sources).Witness.Edge != boxRim || !CylinderSide(piece.Sources).IsOnFace)
                    continue;
                if (staged.HasValue || i == excludedIndex || piece.Interval != range || section.Contacts.Count != 2 ||
                    !section.Contacts.TryGetValue(piece.Start, out var oldStart) ||
                    !section.Contacts.TryGetValue(piece.End, out var oldEnd) ||
                    !TryReadAffine(section.Curve, range, out var guide) ||
                    (cylinderFirst ? section.SecondTrim : section.FirstTrim) is not ICurve3d oldBoxUv ||
                    !TryReadAffine(oldBoxUv, range, out var boxTrim))
                    return false;

                var nearAtStart = BoxSide(oldStart.Sources).Witness.Vertex == near.Corner;
                var nearContact = nearAtStart ? oldStart : oldEnd;
                var farContact = nearAtStart ? oldEnd : oldStart;
                if (BoxSide(nearContact.Sources).Witness.Vertex != near.Corner ||
                    BoxSide(farContact.Sources).Witness.Vertex != farCorner ||
                    !Meets(nearContact.Guide, nearBox, roundoff) || !Meets(farContact.Guide, opposite, roundoff))
                    return false;

                var boxForward = nearAtStart == (boxEdge.StartVertex == near.Corner);
                if (!SameAffineClock(guide, authoredLine, boxForward) ||
                    !SameAffineClock(boxTrim, authoredBoxTrim, boxForward))
                    return false;
                var startUv = nearAtStart ? nearUv : farUv;
                var endUv = nearAtStart ? farUv : nearUv;
                var capTrim = new BSplineCurve(1, [startUv, endUv], [range.Min, range.Min, range.Max, range.Max]);

                // Keep the original same-clock box guide and prove both independent support lifts.
                var capZone = cap.Tolerance > 0 ? cap.Tolerance : cylinder.Tolerance;
                var edgeZone = boxEdge.Tolerance > 0 ? boxEdge.Tolerance : box.Tolerance;
                var scale = Math.Max(nearBox.MaximumMagnitude, Math.Max(near.Point.MaximumMagnitude, opposite.MaximumMagnitude));
                var capReach = Math.Min(CoincidenceTolerance.GetReach(Math.Min(tolerance, Math.Min(capZone, edgeZone)), 0, scale, 0),
                    ((Interval)inset).TightAdd(4 * roundoff).High);
                if (!ProveAffineLift(guide, capTrim, cap, capPlane, capReach, out var capLift) ||
                    !ProveAffineLift(guide, boxTrim, boxSurface, sidePlane, roundoff, out var boxLift))
                    return false;

                var first = new ProtoFaceTrace(cylinder, cylinderCap, new(cap.Surface, capTrim));
                var second = new ProtoFaceTrace(box, boxFace, new(boxSurface.Surface, boxTrim));
                var replacement = PrepareProvedPositiveTangentFaceIntersection(section.Curve, cylinderFirst ? first : second,
                    cylinderFirst ? second : first, tolerance, cylinderFirst ? capLift : boxLift, cylinderFirst ? boxLift : capLift,
                    cancellationToken);
                if (replacement.Pieces is not [var rebuilt] || rebuilt.Interval != range || replacement.Contacts.Count != 2 ||
                    !rebuilt.Sources.IsSameAs(piece.Sources) ||
                    !ReadEndpoint(nearAtStart ? rebuilt.Start : rebuilt.End, near.Corner, near.WallUv.X, near.Point) ||
                    !ReadEndpoint(nearAtStart ? rebuilt.End : rebuilt.Start, farCorner, oppositeClock, opposite))
                    return false;
                spendsRoundoff = capLift > tolerance;
                if (spendsRoundoff || !coincident)
                {
                    var nearStation = nearAtStart ? rebuilt.Start : rebuilt.End;
                    var rimContact = CylinderSide(replacement.Contacts[nearStation].Sources);
                    replacement.Pieces[0] = rebuilt with
                    {
                        HeldTangentBaseRim = new(rimContact, cap.Surface, nearStation.Parameter, rimClockReach, nearBox, capReach, roundoff),
                    };
                }
                replacement = cylinderFirst
                    ? replacement with { SecondTrim = section.SecondTrim }
                    : replacement with { FirstTrim = section.FirstTrim };
                staged = new(target, i, replacement);

                bool ReadEndpoint(FaceIntersectionStation station, BrepVertexId corner, double clock, Point3d point)
                {
                    if (!replacement.Contacts.TryGetValue(station, out var contact))
                        return false;
                    var side = CylinderSide(contact.Sources).Witness;
                    return BoxSide(contact.Sources).Witness.Vertex == corner &&
                        side.Edge == rim && side.EdgeParameter is { } at && Math.Abs(at - clock) <= rimClockReach &&
                        Meets(side.Point, point, roundoff);
                }
            }
            return staged.HasValue;
        }

        ProtoBoundaryContact CylinderSide(ProtoEdgeSources sources) => cylinderFirst ? sources.First : sources.Second;
        ProtoBoundaryContact BoxSide(ProtoEdgeSources sources) => cylinderFirst ? sources.Second : sources.First;

        static bool Meets(Point3d a, Point3d b, double within) =>
            CurveGapQueries.TryBoundPointDistance(a, b, out var gap) && gap <= within;

        bool SameAffineClock(BSplineCurve candidate, BSplineCurve authored, bool forward) =>
            Meets(candidate.ControlPoints[0], authored.ControlPoints[forward ? 0 : 1], roundoff) &&
            Meets(candidate.ControlPoints[1], authored.ControlPoints[forward ? 1 : 0], roundoff);

        static bool TryReadAffine(ICurve3d curve, ParameterInterval clock, [NotNullWhen(true)] out BSplineCurve? result)
        {
            if (BrepCurveGeometry.ReadExactAffineSpline(curve, clock) is { Degree: 1, ControlPoints.Length: 2 } line &&
                clock.HasSameBounds(line.DomainStart, line.DomainEnd) &&
                (line.Weights.IsEmpty || line.Weights[0] == line.Weights[1]))
            {
                result = line;
                return true;
            }
            result = null;
            return false;
        }

        static bool ProveAffineLift(BSplineCurve guide, BSplineCurve uv, BrepFace face, PlanarSurface3d plane, double within,
            out double upper)
        {
            upper = 0;
            var form = face.Surface;
            var domain = form.ActiveSurfaceBounds;
            if (!(within > 0 && double.IsFinite(within)) || (face.ModeledDomain ?? domain) != domain ||
                form is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } ||
                form.KnotsU is not [var u0, var u1, var u2, var u3] || u0 != u1 || u2 != u3 ||
                form.KnotsV is not [var v0, var v1, var v2, var v3] || v0 != v1 || v2 != v3)
                return false;

            var origin = new RoundedVector3d(plane.Origin);
            var axisU = new RoundedVector3d(plane.AxisU);
            var axisV = new RoundedVector3d(plane.AxisV);
            var maximum = 0d;
            for (var i = 0; i < 2; i++)
            {
                var point = uv.ControlPoints[i];
                if (point.Z != 0 || !domain.Contains(new(point.X, point.Y)))
                    return false;
                var lift = origin + axisU * point.X + axisV * point.Y;
                maximum = Math.Max(maximum, (new RoundedVector3d(guide.ControlPoints[i]) - lift).ScaledLength().High);
            }
            upper = ((Interval)maximum).TightAdd(Brep.BoundEdgeTrimPlaneForm(plane, form)).High;
            return upper <= within;
        }
    }
}
