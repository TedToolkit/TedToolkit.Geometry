// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts place_on_three_surfaces and common_point in topology/proto_topology/p1/proto.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    internal bool PlaceOnThreeSurfaces(ProtoVertexId id, int definitionIndex, bool allowParametric = false,
        CancellationToken cancellationToken = default)
    {
        var vertex = RequireVertex(id);
        var definition = vertex.Definitions[definitionIndex];
        if (definition.First is not { } first || definition.Second is not { } second)
            return false;
        if (first.IsOnFace)
            (first, second) = (second, first);
        if (first.Witness.Vertex is not null || first.Witness.Edge is not { } edge ||
            !second.IsOnFace || second.Witness.Face is not { } face)
            return false;

        Span<BrepFaceId> adjacent = stackalloc BrepFaceId[2];
        var count = 0;
        foreach (var use in first.Body.GetRadialEdgeUses(edge))
        {
            if (adjacent[..count].Contains(use.Face))
                continue;
            if (count == adjacent.Length)
                return false;
            adjacent[count++] = use.Face;
        }
        if (count != adjacent.Length)
            return false;
        var faceA = first.Body.GetFace(adjacent[0]);
        var faceB = first.Body.GetFace(adjacent[1]);
        var faceC = second.Body.GetFace(face);
        var placementPoint = ReadImplicitSupport(faceA) is { } a && ReadImplicitSupport(faceB) is { } b &&
            ReadImplicitSupport(faceC) is { } c ? FindCommonPoint(a, b, c, definition.Position) : null;
        if (placementPoint is null && allowParametric)
            placementPoint = FindParametricCrossing(faceA.Surface, faceB.Surface, faceC.Surface,
                definition.Position, definition.Tolerance, first.Witness.Face == adjacent[0] ? first.Witness.SurfaceParameters : null,
                first.Witness.Face == adjacent[1] ? first.Witness.SurfaceParameters : null, second.Witness.SurfaceParameters,
                cancellationToken);
        if (placementPoint is not { } point)
            return false;

        var shift = point.OffsetFrom(definition.Position);
        var movement = shift.Length;
        if (!(movement <= definition.Tolerance && movement > 1.7763568394002505e-15 * (1 + definition.Position.MaximumMagnitude)))
            return false;
        var placement = vertex.Position.Along(shift, 1d / vertex.Definitions.Count);
        if (!placement.IsFinite || CoverDefinition(vertex, definitionIndex, point) is not { } needed ||
            GrowthReachesAnother(id, definitionIndex, point, definition.Tolerance, needed, cancellationToken))
            return false;
        vertex.Definitions[definitionIndex] = definition with { Position = point, Tolerance = needed };
        vertex.Tolerance = Math.Max(vertex.Tolerance, needed);
        vertex.Place(placement);
        return true;
    }

    // The native CCI refinement screens the normal triple product before the bounded three-surface solve.
    private static Point3d? FindParametricCrossing(BSplineSurface a, BSplineSurface b, BSplineSurface c, Point3d start,
        double tolerance, Point2d? seedA, Point2d? seedB, Point2d? seedC, CancellationToken cancellationToken)
    {
        if (!TrySeed(a, seedA, out var sa, out var na) || !TrySeed(b, seedB, out var sb, out var nb) ||
            !TrySeed(c, seedC, out var sc, out var nc))
            return null;
        const double minimumTriple = .0043633092847466;
        const double parallelCosine = .9986295347545738; // cos(3 degrees)
        if (Math.Abs(na.Dot(nb)) >= parallelCosine || Math.Abs(na.Dot(nc)) >= parallelCosine ||
            Math.Abs(nb.Dot(nc)) >= parallelCosine || Math.Abs(nc.Dot(na.Cross(nb))) < minimumTriple)
            return null;

        return SurfaceIntersections.TryIntersectThreeSurfaces(sa, sb, sc, out var hit, tolerance / 2000, cancellationToken)
            ? hit.Point : null;

        bool TrySeed(BSplineSurface surface, Point2d? hint, out SurfaceIntersectionSeed seed, out Vector3d normal)
        {
            seed = default;
            normal = default;
            var domain = surface.ActiveSurfaceBounds;
            var seedUv = hint is { IsFinite: true } preferred ? domain.Clamp(preferred) :
                new Point2d(domain.U.Midpoint, domain.V.Midpoint);
            if (!(tolerance / 2000 > 0) || !surface.TryDropPointFromSeed(start, domain, seedUv, out var foot) ||
                foot.Distance > tolerance)
                return false;
            var (_, u, v) = surface.EvaluateWithDerivatives(foot.Parameters.X, foot.Parameters.Y);
            if (!u.TryNormalizeDirection(out var unitU) || !v.TryNormalizeDirection(out var unitV) ||
                !unitU.Cross(unitV).TryNormalizeDirection(out normal))
                return false;
            seed = new(surface, domain, foot.Parameters);
            return true;
        }
    }

    private static ImplicitSupport? ReadImplicitSupport(BrepFace face)
    {
        if (face.ProceduralBlend is not null)
            return null;
        try
        {
            var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.NurbsForm, relativeTolerance: 0);
            if (plane is not null)
            {
                if (plane.AxisU.TryNormalizeDirection(out var u) && plane.AxisV.TryNormalizeDirection(out var v) &&
                    u.Cross(v).TryNormalizeDirection(out var normal))
                    return new(plane.Origin, normal, 0, 0, SupportKind.Plane);
                return null;
            }

            ISurface3d? analytic = face.SurfaceLabel switch
            {
                CylinderFaceLabel c => new CylinderSurface3d(c.Frame, c.Radius),
                ConeFaceLabel c => new ConeSurface3d(c.Frame, c.RadiusAtOrigin, c.HalfAngleRadians),
                SphereFaceLabel s => new SphereSurface3d(s.Frame, s.Radius),
                _ => null,
            };
            if (analytic is null || !face.Surface.LiesOnAnalyticSupport(analytic))
                analytic = face.Surface.RecognizeAnalyticSupport(0);
            return analytic switch
            {
                CylinderSurface3d c => new(c.Frame.Origin, c.Frame.ZAxis, c.Radius, 0, SupportKind.Cone),
                ConeSurface3d c => new(c.Frame.Origin, c.Frame.ZAxis, c.RadiusAtOrigin, Math.Tan(c.HalfAngleRadians), SupportKind.Cone),
                SphereSurface3d s => new(s.Frame.Origin, default, s.Radius, 0, SupportKind.Sphere),
                _ => null,
            };
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return null;
        }
    }

    private static Point3d? FindCommonPoint(ImplicitSupport a, ImplicitSupport b, ImplicitSupport c, Point3d start)
    {
        var threshold = 8.881784197001252e-16 * (1 + start.MaximumMagnitude);
        var point = start;
        for (var step = 0; step < 32; step++)
        {
            if (!a.TryReadEquation(point, out var av, out var an) || !b.TryReadEquation(point, out var bv, out var bn) ||
                !c.TryReadEquation(point, out var cv, out var cn))
                return null;
            var bc = bn.Cross(cn);
            var determinant = an.Dot(bc);
            if (!(Math.Abs(determinant) > 1e-12))
                return null;

            // Each equation is scaled to unit gradient before solving the three Newton rows.
            var delta = bc.Scale(-av).Add(cn.Cross(an).Scale(-bv)).Add(an.Cross(bn).Scale(-cv)).Scale(1 / determinant);
            point = point.Along(delta, 1);
            if (!point.IsFinite)
                return null;
            if (delta.Length <= threshold)
                return point;
        }
        return null;
    }

    private enum SupportKind { Plane, Cone, Sphere }

    private readonly record struct ImplicitSupport(Point3d Origin, Vector3d Axis, double Radius, double Slope, SupportKind Kind)
    {
        internal bool TryReadEquation(Point3d point, out double value, out Vector3d normal)
        {
            var fromOrigin = point.OffsetFrom(Origin);
            if (Kind == SupportKind.Plane)
            {
                normal = Axis;
                value = fromOrigin.Dot(normal);
                return double.IsFinite(value);
            }

            var axial = Kind == SupportKind.Cone ? fromOrigin.Dot(Axis) : 0;
            var radial = fromOrigin.Subtract(Axis.Scale(axial));
            var radius = Radius + Slope * axial;
            var gradient = radial.Subtract(Axis.Scale(radius * Slope)).Scale(2);
            value = radial.LengthSquared - radius * radius;
            if (!gradient.TryGetLengthAndDirection(out var scale, out normal) || !double.IsFinite(scale))
                return false;
            value /= scale;
            return double.IsFinite(value);
        }
    }
}
