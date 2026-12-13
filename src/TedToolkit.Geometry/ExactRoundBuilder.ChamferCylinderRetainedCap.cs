// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular exterior disk preceding the collapsed rim in SolidCore #17198.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryChamferCylinderWithRetainedCap(Brep body, BrepChamferPreparation prepared, double tolerance,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId chamferFace)
    {
        result = null;
        chamferFace = default;
        if (ReadCylinderCapChamferStock(body, prepared, tolerance, toApex: false) is not { } stock ||
            !TryClipChamferCylinder(body, stock.Wall, stock.Lower, stock.Upper, stock.Station, stock.Reach,
                out var cylinder, out var lowerRail, out var heldSeam, out var wallTrims))
            return false;

        var wall = stock.Wall;
        var frame = wall.Label.Frame;
        var axis = frame.ZAxis;
        var lowerFrame = frame.Translate(axis.Scale(stock.Station));
        var upperFrame = frame.Translate(axis.Scale(wall.Domain.V.Max));
        var rise = wall.Domain.V.Max - stock.Station;
        var ratio = stock.RemainingRadius / wall.Label.Radius;
        var points = new Point3d[2 * lowerRail.ControlPoints.Length];
        var weights = new double[points.Length];
        for (var i = 0; i < lowerRail.ControlPoints.Length; i++)
        {
            var point = lowerRail.ControlPoints[i];
            var offset = point.OffsetFrom(lowerFrame.Origin);
            var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
            points[2 * i] = point;
            points[2 * i + 1] = upperFrame.Origin.Along(radial, ratio);
            weights[2 * i] = weights[2 * i + 1] = lowerRail.Weights[i];
        }

        var cone = new BSplineSurface(lowerRail.Degree, 1, points, lowerRail.Knots, [0, 0, rise, rise], weights);
        var capRail = cone.CreateIsoCurveAtV(rise);
        var capFirst = prepared.FirstSupport == stock.Upper.Id;
        if (capFirst)
            cone = cone.ReverseV();
        var label = new ConeFaceLabel(lowerFrame, wall.Label.Radius, -Math.PI / 4);
        if (!cone.LiesOnAnalyticSupport(new ConeSurface3d(lowerFrame, wall.Label.Radius, label.HalfAngleRadians)))
            return false;
        var meridian = new LineSegment3d(lowerRail.ControlPoints[0], capRail.ControlPoints[0]).ToBSplineCurve()
            .Reparameterize(new(0, rise));
        return TryAssembleCylinderRimWithRetainedCap(body, stock, cylinder, heldSeam, wallTrims, cone, label,
            lowerRail, capRail, new Circle3d(lowerFrame, wall.Label.Radius), new Circle3d(upperFrame, stock.RemainingRadius),
            meridian, capFirst, wallVertexZone: 0, out result, out chamferFace);
    }

    private static bool TryAssembleCylinderRimWithRetainedCap(Brep body, CylinderCapChamferStock stock, BrepFace cylinder,
        BrepEdge heldSeam, BrepTrim[] wallTrims, BSplineSurface band, IBrepFaceLabel label, BSplineCurve wallRail,
        BSplineCurve capRail, Circle3d wallCircle, Circle3d capCircle, BSplineCurve meridian, bool capFirst, double wallVertexZone,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId trimFace)
    {
        result = null;
        trimFace = default;
        var wall = stock.Wall;
        var upper = stock.Upper;
        var u = wall.Domain.U;
        var bandClock = band.ActiveSurfaceBounds.V;
        if (!HasSameConsumedWallRim(wallRail, band.CreateIsoCurveAtV(capFirst ? bandClock.Max : bandClock.Min), stock.Reach) ||
            !HasSameConsumedWallRim(capRail, band.CreateIsoCurveAtV(capFirst ? bandClock.Min : bandClock.Max), stock.Reach) ||
            !TryBuildRetainedChamferCapTrim(upper, capRail, stock.Reach, out var topGuide))
            return false;

        var capRailId = new BrepEdgeId(body.Edges.Length);
        var bandSeamId = new BrepEdgeId(capRailId.Index + 1);
        var capVertex = new BrepVertexId(body.Vertices.Length);
        var bandSeam = new BrepEdge(meridian, bandClock, upper.Vertex, capVertex);
        if (!CheckApexChamferSeam(band, u.Min, bandSeam, capFirst, stock.Reach) ||
            !CheckApexChamferSeam(band, u.Max, bandSeam, capFirst, stock.Reach))
            return false;

        BrepVertex[] vertices = [.. body.Vertices, new(capRail.ControlPoints[0])];
        vertices[upper.Vertex.Index] = new(wallRail.ControlPoints[0]) { Tolerance = wallVertexZone };
        var oldRim = body.GetEdge(upper.Rim);
        var edges = new BrepEdge[body.Edges.Length + 2];
        body.Edges.CopyTo(edges);
        edges[wall.Seam.Index] = heldSeam;
        edges[upper.Rim.Index] = oldRim with { Curve = wallRail, CurveLabel = wallCircle };
        edges[capRailId.Index] = oldRim with { Curve = capRail, StartVertex = capVertex, EndVertex = capVertex,
            CurveLabel = capCircle };
        edges[bandSeamId.Index] = bandSeam;

        var lowerRailId = capFirst ? capRailId : upper.Rim;
        var upperRailId = capFirst ? upper.Rim : capRailId;
        Point3d a = new(u.Min, bandClock.Min, 0), b = new(u.Max, bandClock.Min, 0);
        Point3d c = new(u.Max, bandClock.Max, 0), d = new(u.Min, bandClock.Max, 0);
        BrepTrim[] bandTrims =
        [
            new(lowerRailId, null, false, BrepPrimitives.RingIsoTrim(a, b, oldRim.Interval)),
            new(bandSeamId, null, capFirst, BrepPrimitives.RingIsoTrim(capFirst ? c : b, capFirst ? b : c, bandClock)),
            new(upperRailId, null, true, BrepPrimitives.RingIsoTrim(d, c, oldRim.Interval)),
            new(bandSeamId, null, !capFirst, BrepPrimitives.RingIsoTrim(capFirst ? d : a, capFirst ? a : d, bandClock)),
        ];
        var bandLoop = new BrepLoopId(body.Loops.Length);
        BrepLoop[] loops = [.. body.Loops, new(bandTrims)];
        loops[wall.Loop.Index] = new(wallTrims);
        loops[upper.Loop.Index] = new([upper.Trim with { Edge = capRailId, ParameterCurve = topGuide }]);
        var added = new BrepFaceId(body.Faces.Length);
        BrepFace[] faces = [.. body.Faces, new BrepFace(band, [bandLoop], wall.Face.FirstSideIsReversed ^ capFirst,
            modeledDomain: band.ActiveSurfaceBounds, surfaceLabel: label)];
        faces[wall.Id.Index] = cylinder;
        var shells = Array.ConvertAll(body.Shells.ToArray(), shell =>
        {
            var wallSide = shell.Faces.ToArray().Single(use => use.Face == wall.Id);
            return new BrepShell(shell.Region, [.. shell.Faces, new(added, wallSide.IsReversed ^ capFirst)]);
        });
        var rebuilt = new Brep(vertices, edges, loops, faces, shells, body.Regions.ToArray(), tolerance: body.Tolerance);
        if (!rebuilt.IsManifoldSolid || rebuilt.GetMaterialCensus() != (1, 0) ||
            !rebuilt.CheckBrep(BrepValidationLevel.Full).IsValid || !rebuilt.CheckOutwardSolid().IsOutward)
            return false;

        result = rebuilt;
        trimFace = added;
        return true;
    }

    private static bool TryBuildRetainedChamferCapTrim(ConsumedWallCap cap, BSplineCurve rail, double reach,
        [NotNullWhen(true)] out BSplineCurve? guide)
    {
        guide = null;
        var pointNet = new Point3d[rail.ControlPoints.Length];
        var plane = cap.Face.Plane;
        for (var i = 0; i < pointNet.Length; i++)
        {
            var point = rail.ControlPoints[i];
            var uv = plane?.GetParameters(point) ?? cap.Chart.ParametersOf(point);
            if (!cap.Chart.U.Contains(uv.X) || !cap.Chart.V.Contains(uv.Y) || !(rail.Weights[i] > 0))
                return false;
            pointNet[i] = new(uv.X, uv.Y, 0);
        }
        var trim = new BSplineCurve(rail.Degree, pointNet, rail.Knots, rail.Weights);
        if (plane is null)
        {
            if (!BoundChamferApexAffineCap(cap.Face.Surface, trim, null, rail, reach))
                return false;
        }
        else
        {
            var remaining = ((RoundedInterval)reach).TightSubtract(Brep.BoundEdgeTrimPlaneForm(plane, cap.Face.Surface)).Low;
            for (var i = 0; i < pointNet.Length; i++)
            {
                var uv = pointNet[i];
                var fitted = new RoundedVector3d(plane.Origin) + new RoundedVector3d(plane.AxisU) * uv.X +
                    new RoundedVector3d(plane.AxisV) * uv.Y;
                if (!(remaining >= 0 && (fitted - new RoundedVector3d(rail.ControlPoints[i])).ScaledLength().High <= remaining))
                    return false;
            }
        }
        guide = trim;
        return true;
    }
}
