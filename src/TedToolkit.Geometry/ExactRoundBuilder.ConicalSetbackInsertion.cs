// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the round/round and round/side-face cuts from SolidCore's blend/fillet_geom/p4.rs.
// The shared section follows blend/fillet_corner/topology/join.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed partial class CurvedSetbackAttachment
    {
        private bool TryBuildConicalRim(int circular, BrepVertexId seam, BrepEdgeRound continued)
        {
            if ((uint)continued.Edge.Index >= host.Edges.Length || !Touches(host.GetEdge(continued.Edge), seam) ||
                continued.Radius != selected[circular].Radius ||
                !TryReadSector(host, selected[circular].Edge, out var firstSector) ||
                !TryReadSector(host, continued.Edge, out var secondSector) ||
                !TryCommonFace(firstSector, secondSector, out var top))
                return false;
            var currentCone = firstSector.Other(top);
            var nextCone = secondSector.Other(top);
            var sideIndex = Array.IndexOf(input.FaceIds, currentCone);
            var topIndex = Array.IndexOf(input.FaceIds, top);
            if (currentCone == nextCone || sideIndex < 0 || topIndex < 0 ||
                input.Faces[sideIndex].Surface is not ConeSurface3d cone ||
                input.Faces[topIndex].Surface is not PlanarSurface3d ||
                !host.GetFace(nextCone).Surface.LiesOnAnalyticSupport(cone))
                return false;

            var extraGuide = host.GetEdge(continued.Edge);
            var far = Other(extraGuide, seam);
            var diameter = Array.FindIndex(selected, item => item.Edge != selected[circular].Edge && Touches(host.GetEdge(item.Edge), far));
            if (diameter < 0 || input.RoundLabels[diameter] is not CylinderFaceLabel straight ||
                !TryReadSector(host, selected[diameter].Edge, out var diameterSector) ||
                !TryCommonFace(diameterSector, firstSector, out var diameterTop) || diameterTop != top ||
                !TrySideEdge(currentCone, seam, out var seamGuide, out var seamNeighbor) || seamNeighbor != nextCone)
                return false;
            var wall = diameterSector.Other(top);
            var wallIndex = Array.IndexOf(input.FaceIds, wall);
            if (wallIndex < 0 || input.Faces[wallIndex].Surface is not PlanarSurface3d ||
                !TryReadLeaving(extraGuide, seam, out var direction) ||
                !TryReadOpenCircle(extraGuide, tolerance / 8, out var circle, out var width) ||
                !TrySideEdge(wall, far, out var wallGuide, out var wallNeighbor) || wallNeighbor != nextCone ||
                !TryFindLoop(nextCone, continued.Edge, out var coneLoop))
                return false;

            var at = host.GetVertex(seam).Point;
            var sense = Math.Sign(cone.Frame.ZAxis.Cross(at.OffsetFrom(circle.Center)).Dot(direction));
            var (first, _) = Supports(circular);
            var topFirst = first == top;
            var planeSupport = input.Faces[topIndex];
            var coneSupport = input.Faces[sideIndex];
            var plane = new RollingBallSupport(planeSupport.Surface, planeSupport.OrientOffset(-continued.Radius));
            var flank = new RollingBallSupport(cone, coneSupport.OrientOffset(-continued.Radius));
            if (!_selected.Add(continued.Edge) || sense == 0 ||
                !TryCreateCircularRound(topFirst ? plane : flank, topFirst ? flank : plane, at, sense * width, out var arc, tolerance))
                return false;

            if (!TryJoinSetbackRim(circular, seam, seamGuide, currentCone, arc.Surface, out var seamEdge))
                return false;

            var straightForm = input.Rounds[diameter].Surface;
            if (!TryReadConicalMiter(straight, cone, arc, planeSupport, input.Faces[wallIndex],
                    host.GetVertex(far).Point, topFirst, ref straightForm, out var onRound, out var onCone, nextCone))
                return false;

            var topVertex = AddVertex(onRound.Curve.Evaluate(0));
            var coneVertex = AddVertex(onRound.Curve.Evaluate(1));
            var wallVertex = AddVertex(onCone.Curve.Evaluate(1));
            var between = AddEdge(onRound.Curve, topVertex, coneVertex);
            var coneTrim = AddEdge(onCone.Curve, coneVertex, wallVertex);
            if (!TryCut(wallGuide, far, wallVertex))
                return false;
            Attach(coneLoop, new(coneTrim, onCone.SecondTrim));
            var straightEnds = new Dictionary<BrepFaceId, RailEnd>
            {
                [top] = new(topVertex, onRound.FirstTrim.Evaluate(0).X),
                [wall] = new(wallVertex, onCone.FirstTrim.Evaluate(1).X),
            };
            var circularEnds = new Dictionary<BrepFaceId, RailEnd>
            {
                [top] = new(topVertex, onRound.SecondTrim.Evaluate(0).X),
                [nextCone] = new(coneVertex, onRound.SecondTrim.Evaluate(1).X),
            };
            var capped = Enumerable.Range(0, selected.Length).Single(i => i != diameter && i != circular);
            return TryKeepRound(diameter, straightForm, straightEnds, [new(between, onRound.FirstTrim), new(coneTrim, onCone.FirstTrim)]) &&
                TryKeepRoundSegment(continued.Edge, topFirst ? (top, nextCone) : (nextCone, top), arc.Surface,
                    arc.SurfaceLabel, circularEnds, [new(between, onRound.SecondTrim)], seamEdge, out _) && TryCapRound(capped);
        }

        private bool TryReadConicalMiter(CylinderFaceLabel straight, ConeSurface3d cone, CircularRoundPatch arc, SetbackFace top,
            SetbackFace wall, Point3d far, bool topFirst, ref BSplineSurface straightForm,
            [NotNullWhen(true)] out SetbackTrimTrace? onRound,
            [NotNullWhen(true)] out SetbackTrimTrace? onCone, BrepFaceId side)
        {
            onRound = null;
            onCone = null;
            var up = top.OutwardNormal;
            var across = wall.OutwardNormal;
            var along = straight.Frame.ZAxis;
            var torus = arc.SurfaceLabel;
            var r = straight.Radius;
            var s = torus.MinorRadius;
            var topCenter = torus.Frame.Origin.Along(up, s);
            var coneRail = topFirst ? arc.SecondRail : arc.FirstRail;
            var depth = topCenter.OffsetFrom(coneRail.Circle.Center).Dot(up);
            if (!(depth > tolerance && depth < Math.Min(r, s) - tolerance) ||
                Math.Abs(up.Dot(across)) > 1e-10 || Math.Abs(up.Dot(along)) > 1e-10 || Math.Abs(across.Dot(along)) > 1e-10 ||
                up.Cross(cone.Frame.ZAxis).Length > 1e-10 || Math.Abs(topCenter.OffsetFrom(far).Dot(up)) > tolerance ||
                Math.Abs(topCenter.OffsetFrom(straight.Frame.Origin).Dot(up) - r) > tolerance)
                return false;
            var xWall = far.OffsetFrom(topCenter).Dot(across);
            var yFar = far.OffsetFrom(topCenter).Dot(along);
            if (!(Math.Abs(yFar) > tolerance) ||
                Math.Abs(far.OffsetFrom(straight.Frame.Origin).Dot(across) - r) > tolerance)
                return false;
            var split = 2 * Math.Asin(Math.Sqrt(depth / (2 * r)));
            var end = Read(Math.PI / 2, false);
            var uLimit = straightForm.DomainU.End;
            var vMiddle = double.Lerp(straightForm.DomainV.Start, straightForm.DomainV.End, .5);
            var tip = straightForm.EvaluateJet(uLimit, vMiddle, SplineKnotSide.Left);
            if (!tip.DerivativeU.TryNormalizeDirection(out var forward))
                return false;
            var extra = end.OffsetFrom(tip.Position).Dot(forward);
            if (extra >= -tolerance)
                straightForm = straightForm.ExtendToParameter(uLimit + (Math.Max(0, extra) + 4 * tolerance) / tip.DerivativeU.Length,
                    SurfaceParameterAxis.U);
            return TryFitSetbackTrim(t => Read(t * split, true), straightForm, arc.Surface, tolerance, out onRound) &&
                TryFitSetbackTrim(t => Read(double.Lerp(split, Math.PI / 2, t), false), straightForm,
                    host.GetFace(side).Surface, tolerance, out onCone);

            Point3d Read(double angle, bool onTorus)
            {
                // Both cuts lie on the diameter cylinder. Before the torus rail
                // its profile selects the radial coordinate. Beyond it use the cone.
                var x = xWall - r + r * Math.Sin(angle);
                var sinHalf = Math.Sin(angle / 2);
                var z = 2 * r * sinHalf * sinHalf;
                var height = topCenter.Along(up, -z);
                var rho = onTorus ? torus.MajorRadius + Math.Sqrt(z * (2 * s - z))
                    : cone.RadiusAtOrigin + cone.Slope * height.OffsetFrom(cone.Frame.Origin).Dot(cone.Frame.ZAxis);
                var y = Math.CopySign(Math.Sqrt((rho - x) * (rho + x)), yFar);
                return height.Along(across, x).Along(along, y);
            }
        }
    }
}
