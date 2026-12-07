// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the cylinder and torus extensions in SolidCore's blend/fillet_solver/p2.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal sealed record MixedRoundPreparation(MixedRoundRing Ring, StraightRoundPatch Convex, CircularRoundPatch Concave,
    Brep Corner, MixedRoundCornerPlacement Placement)
{
    internal (BSplineSurface Convex, BSplineSurface Concave)? ChamferCharts { get; init; }
}

public static partial class ExactRoundBuilder
{
    internal static bool TryPrepareMixedRound(Brep body, BrepEdgeRound first, BrepEdgeRound second,
        double tolerance, double tangencyTolerance, [NotNullWhen(true)] out MixedRoundPreparation? preparation) =>
        TryPrepareMixedBlend(body, first.Edge, first.Radius, second.Edge, second.Radius, tolerance, tangencyTolerance,
            chamfer: false, out preparation);

    internal static bool TryPrepareMixedChamfer(Brep body, BrepEdgeId first, double firstOffset, BrepEdgeId second,
        double secondOffset, double tolerance, double tangencyTolerance, [NotNullWhen(true)] out MixedRoundPreparation? preparation) =>
        TryPrepareMixedBlend(body, first, firstOffset, second, secondOffset, tolerance, tangencyTolerance,
            chamfer: true, out preparation);

    private static bool TryPrepareMixedBlend(Brep body, BrepEdgeId first, double firstSize, BrepEdgeId second, double secondSize,
        double tolerance, double tangencyTolerance, bool chamfer, [NotNullWhen(true)] out MixedRoundPreparation? preparation)
    {
        preparation = null;
        if (!(firstSize > tolerance && secondSize > tolerance && double.IsFinite(firstSize) && double.IsFinite(secondSize)))
            return false;

        try
        {
            if (!TryReadMixedRoundRing(body, first, second, tolerance, tangencyTolerance, out var ring))
                return false;
            var (convexRadius, concaveRadius) = ring.Convex == first ? (firstSize, secondSize) : (secondSize, firstSize);
            if (!TryCreateMixedRoundCharts(body, ring, convexRadius, concaveRadius, tolerance, out var support,
                    out var convex, out var concave))
                return false;
            // An extended circular rail can meet the line on either side of the vertex.
            // Seed the intersection inside the original convex guide's direction.
            var extendedLength = convex.Centerline.End.OffsetFrom(convex.Centerline.Start).Length;
            var reach = Math.Min(Math.Max(convexRadius, concaveRadius), extendedLength / 2);
            var crossingSeed = support.Vertex.Along(support.AlongConvexEdge, -reach);
            var lower = chamfer ? CreateMixedChamferChart(convex.Surface) : convex.Surface;
            var upper = chamfer ? CreateMixedChamferChart(concave.Surface) : concave.Surface;
            if (!MixedRoundCorner.TryPrepareTopology(lower, upper, support, crossingSeed,
                    tolerance, out var corner, out var placement, chamfer))
                return false;
            preparation = new(ring, convex, concave, corner, placement)
                { ChamferCharts = chamfer ? (lower, upper) : null };
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    // A linear section joins the same two contact points as the arc. The clamped
    // round charts already contain the exact compatible spline rows of those rails.
    private static BSplineSurface CreateMixedChamferChart(BSplineSurface source)
    {
        var points = new Point3d[checked(source.ControlPointCountU * 2)];
        var weights = source.Weights.IsEmpty ? [] : new double[points.Length];
        var last = source.ControlPointCountV - 1;
        for (var i = 0; i < source.ControlPointCountU; i++)
        {
            var start = i * source.ControlPointCountV;
            points[2 * i] = source.ControlPoints[start];
            points[2 * i + 1] = source.ControlPoints[start + last];
            if (weights.Length != 0)
            {
                weights[2 * i] = source.Weights[start];
                weights[2 * i + 1] = source.Weights[start + last];
            }
        }
        return new(source.DegreeU, 1, points, source.KnotsU, [0, 0, 1, 1], weights);
    }

    private static bool TryCreateMixedRoundCharts(Brep body, MixedRoundRing ring, double convexRadius, double concaveRadius,
        double tolerance, out MixedCornerSupportFrame support, [NotNullWhen(true)] out StraightRoundPatch? convex,
        [NotNullWhen(true)] out CircularRoundPatch? concave)
    {
        convex = null;
        concave = null;
        if (!TryReadMixedRoundSupport(body, ring, tolerance, out support, out var sweep, out var arcTangent) ||
            !body.GetFace(ring.ConvexWall).Surface.IsPlanar(tolerance))
            return false;
        var common = ReadPlane(support.Vertex, support.AlongConvexEdge, support.CommonNormal);
        var wall = ReadPlane(support.Vertex, support.AlongConvexEdge, support.ConvexWallNormal);
        var guide = body.GetEdge(ring.Convex);
        var far = guide.StartVertex == ring.Vertex ? guide.EndVertex!.Value : guide.StartVertex!.Value;
        var end = body.GetVertex(far).Point;
        const double surfaceExtensionFactor = .5;
        var extension = surfaceExtensionFactor * support.Vertex.OffsetFrom(end).Length;
        var startHint = end.Along(support.AlongConvexEdge, -extension);
        var endHint = support.Vertex.Along(support.AlongConvexEdge, extension);
        if (!TryCreateStraightRound(new(common, -convexRadius), new(wall, -convexRadius), startHint, endHint,
                out var straight, tolerance) ||
            !TryCreateMixedCircularChart(body.GetFace(ring.ConcaveWall), common, support, arcTangent, sweep,
                concaveRadius, tolerance, out concave))
            return false;
        var surface = straight.Surface.Reparameterize(new(0, 0, 1, 1));
        convex = new(surface, straight.Cylinder, straight.Section, straight.FirstRail, straight.SecondRail, straight.Centerline);
        return true;

        static PlanarSurface3d ReadPlane(Point3d origin, Vector3d tangent, Vector3d normal) =>
            new(origin, tangent, normal.Cross(tangent));
    }

    private static bool TryCreateMixedCircularChart(BrepFace face, PlanarSurface3d common, MixedCornerSupportFrame support,
        Vector3d tangent, double sweep, double radius, double tolerance, [NotNullWhen(true)] out CircularRoundPatch? round)
    {
        round = null;
        var wall = face.SurfaceLabel switch
        {
            CylinderFaceLabel cylinder => new CylinderSurface3d(cylinder.Frame, cylinder.Radius),
            ConeFaceLabel cone => new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            _ => face.Surface.RecognizeAnalyticSupport(tolerance),
        };
        if (wall is not (CylinderSurface3d or ConeSurface3d) || !face.Surface.LiesOnAnalyticSupport(wall) ||
            !TryReadRevolvedSupport(wall, out var revolved))
            return false;

        var delta = support.Vertex.OffsetFrom(support.ConcaveAxisPoint);
        if (!delta.TryNormalizeDirection(out var radial))
            return false;
        // The STEP guide and wall can use independently rounded axes. Align the wall to
        // the common plane and bound the displacement over its entire control hull.
        var axis = support.CommonNormal.Scale(Math.CopySign(1, revolved.Axis.Dot(support.CommonNormal)));
        var height = revolved.Origin.OffsetFrom(support.ConcaveAxisPoint).Dot(axis);
        var origin = support.ConcaveAxisPoint.Along(axis, height);
        var reach = 0d;
        foreach (var point in face.Surface.ControlPoints)
            reach = Math.Max(reach, point.OffsetFrom(revolved.Origin).Length);
        if (!(origin.OffsetFrom(revolved.Origin).Length + reach * axis.Subtract(revolved.Axis).Length <= tolerance / 32) ||
            !Frame3d.TryCreateFromStep(origin, axis, radial, out var wallFrame))
            return false;
        ISurface3d alignedWall = wall is ConeSurface3d coneWall
            ? new ConeSurface3d(wallFrame, coneWall.RadiusAtOrigin, coneWall.HalfAngleRadians)
            : new CylinderSurface3d(wallFrame, revolved.Radius);

        var concaveOffset = Math.CopySign(radius, support.ConcaveWallNormal.Dot(radial));
        var sense = Math.Sign(axis.Cross(radial).Dot(tangent));
        if (sense == 0)
            return false;
        // Extend the open orbit before and after its original guide. This leaves a station
        // where the corner crosses the wall rail even when the rail runs past the vertex.
        var extension = sweep < 350 * (Math.PI / 180) ? (Math.Tau - sweep) / 4 : 0;
        var start = Transform3d.Identity.Rotate(support.ConcaveAxisPoint, axis, -sense * extension).Transform(support.Vertex);
        return TryCreateCircularRound(new(common, radius), new(alignedWall, concaveOffset), start,
            sense * (sweep + 2 * extension), out round, tolerance);
    }
}
