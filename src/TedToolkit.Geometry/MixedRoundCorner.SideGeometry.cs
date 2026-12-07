// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rail pieces and transverse fields of calc_mixed_edge_geom in SolidCore's blend_corner/mixed.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal readonly record struct MixedCornerPreparedTrim(HomogeneousBSplineCurve Boundary, HomogeneousBSplineCurve CrossDerivative,
    HomogeneousBSplineCurve WallRail);

internal readonly record struct MixedCornerSupportFrame(Point3d Vertex, Vector3d CommonNormal, Vector3d AlongConvexEdge,
    Vector3d Seam, Point3d ConcaveAxisPoint, Vector3d ConvexWallNormal, Vector3d ConcaveWallNormal);

internal static partial class MixedRoundCorner
{
    internal static HomogeneousBSplineCurve CreateWallRail(BSplineSurface round, MixedRoundRailPlacement placement)
    {
        var a = placement.TrimEnd.U;
        var b = placement.SeamEnd.U;
        var rail = round.CreateIsoCurveAtV(placement.WallV, new(a, b));
        if (a > b)
            rail = rail.Reverse();
        var curve = HomogeneousBSplineCurve.FromCartesianCurve(rail.Reparameterize(new(0, 1)));
        return curve.AlignContinuity([])[0].NormalizeEndpointWeights();
    }

    private static bool TryCreateChamferSides(MixedCornerPreparedTrim convex, MixedCornerPreparedTrim concave,
        MixedCornerSupportFrame support, [NotNullWhen(true)] out MixedCornerRibbon[]? sides)
    {
        sides = null;
        var start = convex.Boundary.EvaluateJet(0);
        if (!TryCreateInflectionConic(start.Position, support.Vertex, support.CommonNormal, support.AlongConvexEdge,
                start, concave.Boundary.EvaluateJet(0), chamfer: true, out var conic))
            return false;
        var shared = Side(HomogeneousBSplineCurve.FromCartesianCurve(conic).NormalizeEndpointWeights());
        sides =
        [
            Side(convex.Boundary), Side(MakeCornerLine(support.Vertex, convex.WallRail.Evaluate(1))), shared, Side(convex.WallRail),
            shared, Side(concave.WallRail), Side(concave.Boundary), Side(MakeCornerLine(support.Vertex, concave.WallRail.Evaluate(1))),
        ];
        return true;

        static MixedCornerRibbon Side(HomogeneousBSplineCurve boundary) => new(boundary, null, null, default, default);
    }

    internal static bool TryCreateRoundRibbons(MixedCornerPreparedTrim convex, MixedCornerPreparedTrim concave,
        MixedCornerSupportFrame support, [NotNullWhen(true)] out MixedCornerRibbon[]? ribbons, out double seamRate)
    {
        ribbons = null;
        seamRate = 0;
        if (!support.CommonNormal.TryNormalizeDirection(out var axis) ||
            !support.AlongConvexEdge.TryNormalizeDirection(out var along))
            return false;
        var convexStart = convex.Boundary.EvaluateJet(0);
        var concaveStart = concave.Boundary.EvaluateJet(0);
        var crossing = convexStart.Position;
        var vertex = support.Vertex;
        var outward = convex.Boundary.Evaluate(.5).OffsetFrom(crossing).Dot(axis) < 0 ? axis : axis.Scale(-1);
        if (!TryCreateInflectionConic(crossing, vertex, outward, along, convexStart, concaveStart, chamfer: false, out var conic))
            return false;
        var sharedBoundary = HomogeneousBSplineCurve.FromCartesianCurve(conic).NormalizeEndpointWeights();
        var (planar, seam) = CreateSharedRibbonDirections(conic, axis, along, support.Seam, outward, concaveStart.FirstDerivative);
        var convexFoot = convex.WallRail.Evaluate(1);
        var concaveFoot = concave.WallRail.Evaluate(1);
        var offset = concaveFoot.OffsetFrom(support.ConcaveAxisPoint);
        var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
        var radius = radial.Length;
        if (!(radius > 0 && double.IsFinite(radius)) || !radial.TryNormalizeDirection(out var unit) ||
            !support.ConcaveWallNormal.Cross(axis.Cross(unit)).TryNormalizeDirection(out var meridian))
            return false;
        var axialRate = meridian.Dot(axis);
        var radialRate = meridian.Dot(unit) / radius;
        var chainField = ConstantDirection(along);
        var wallTangent = convex.WallRail.EvaluateWithDerivative(0).Derivative;
        var convexWallDirection = ConstantDirection(support.ConvexWallNormal.Cross(wallTangent));
        MixedCornerSide[] sides =
        [
            new(convex.Boundary, chainField, convex.CrossDerivative),
            new(MakeCornerLine(vertex, convexFoot), chainField),
            new(sharedBoundary, null),
            new(convex.WallRail, convexWallDirection),
            new(sharedBoundary, null),
            new(concave.WallRail, MapRibbonDirection(concave.WallRail, Meridian), MapRibbonDirection(concave.WallRail, Turn)),
            new(concave.Boundary, MapRibbonDirection(concave.Boundary, Turn), concave.CrossDerivative),
            new(MakeCornerLine(vertex, concaveFoot), chainField),
        ];
        var scale = 1 + crossing.MaximumMagnitude + vertex.OffsetFrom(crossing).Length;
        return TrySolveRibbons(sides, planar, seam, scale, out ribbons, out seamRate);

        Vector3d Radiation(HomogeneousPoint3d point) => point.Numerator.Subtract(support.ConcaveAxisPoint.OffsetFrom(default).Scale(point.Weight));
        Vector3d Turn(HomogeneousPoint3d point) => axis.Cross(Radiation(point));
        Vector3d Meridian(HomogeneousPoint3d point)
        {
            var r = Radiation(point);
            return axis.Scale(axialRate * point.Weight).Add(r.Subtract(axis.Scale(r.Dot(axis))).Scale(radialRate));
        }
    }

    private static HomogeneousBSplineCurve MakeCornerLine(Point3d a, Point3d b) =>
        new(1, [HomogeneousPoint3d.FromCartesian(a), HomogeneousPoint3d.FromCartesian(b)], [0, 0, 1, 1]);

    private static HomogeneousBSplineCurve ConstantDirection(Vector3d direction) => new(0, [new(direction, 0)], [0, 1]);

    private static HomogeneousBSplineCurve MapRibbonDirection(HomogeneousBSplineCurve curve, Func<HomogeneousPoint3d, Vector3d> map)
    {
        var controls = new HomogeneousPoint3d[curve.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(map(curve.ControlPoints[i]), 0);
        return new(curve.Degree, controls, curve.Knots);
    }
}
