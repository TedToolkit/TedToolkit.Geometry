// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts query/loop.rs::contains_uv_point with signed intersections of the modeled UV curves.

namespace TedToolkit.Geometry;

/// <summary>The location of a parameter relative to a single closed loop.</summary>
public enum BrepLoopUvLocation
{
    /// <summary>The parameter lies outside the loop.</summary>
    Outside,
    /// <summary>The parameter lies inside the loop regardless of winding sense.</summary>
    Inside,
    /// <summary>The parameter lies on the loop boundary.</summary>
    Boundary,
    /// <summary>A trim could not be recovered or the winding could not be resolved.</summary>
    Undetermined,
}

/// <summary>Contains a single loop's classification and its boundary or winding information.</summary>
/// <param name="Location">The location relative to this loop.</param>
/// <param name="Orientation">The UV winding for an inside result.</param>
/// <param name="Edge">The matched spatial edge for a boundary result, when available.</param>
/// <param name="EdgeParameter">The parameter in the matched edge's original interval, when available.</param>
public readonly record struct BrepLoopUvClassification(BrepLoopUvLocation Location, BrepLoopOrientation Orientation = default,
    BrepEdgeId? Edge = null, double? EdgeParameter = null);

public sealed partial class Brep
{
    /// <summary>Classifies a parameter against one loop in its face's natural UV chart.</summary>
    /// <param name="face">The face carrying the loop and defining its UV chart.</param>
    /// <param name="loop">The loop of that face. A point loop classifies every parameter as outside.</param>
    /// <param name="parameters">The finite UV coordinates on the face support.</param>
    /// <param name="modelTolerance">The nonnegative tolerance to map into UV units. Null uses the snapshot tolerance.</param>
    /// <returns>The location and, as applicable, the winding sense or the matched edge and parameter.</returns>
    /// <remarks>Spatial edge matches use each edge's own tolerance. The query also tests the UV trims and connectors across
    /// gaps between consecutive trims. A loop touching a collapsed natural side contains that entire pole side as boundary.
    /// It can recover missing UV curves on spline and planar supports without editing the body.</remarks>
    /// <exception cref="ArgumentException">The loop is absent from the face or the UV coordinates are nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or tolerance is invalid.</exception>
    public BrepLoopUvClassification ClassifyLoopUv(BrepFaceId face, BrepLoopId loop, Point2d parameters, double? modelTolerance = null)
    {
        var entity = RequireFaceForQuery(face);
        if (!entity.Loops.Contains(loop))
            throw new ArgumentException("The loop must belong to the specified face.", nameof(loop));
        if (!double.IsFinite(parameters.X) || !double.IsFinite(parameters.Y))
            throw new ArgumentException("Finite face parameters are required.", nameof(parameters));
        var tolerance = modelTolerance ?? Tolerance;
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));

        var boundary = GetLoop(loop);
        if (boundary.TrimCount == 0)
            return default;
        try
        {
            return ClassifyLoopUv(entity, boundary, parameters, tolerance);
        }
        catch (ArithmeticException)
        {
            return new(BrepLoopUvLocation.Undetermined);
        }
    }

    private BrepLoopUvClassification ClassifyLoopUv(BrepFace face, BrepLoop loop, Point2d uv, double tolerance)
    {
        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        if (face.ProceduralBlend is not null && !domain.Contains(uv))
            return default;
        var (point, du, dv) = face.ProceduralBlend is not null || face.Plane is not null
            ? ReadBoundaryPartials(face, uv, SplineKnotSide.Right)
            : surface.EvaluateForTrim(uv);
        var speed = Math.Max(du.Length, dv.Length);
        var uvTolerance = Math.Max(1e-10, speed > 0 ? tolerance / speed : tolerance);
        if (face is { Plane: null, ProceduralBlend: null } &&
            FindLoopPole(face.NurbsForm, loop, uv, uvTolerance) is { } pole)
            return pole;
        var resolution = FaceUvRegion.ReadResolution(domain);
        var trims = new BrepTrim[loop.TrimCount];
        for (var index = 0; index < trims.Length; index++)
        {
            var trim = loop.GetTrim(index);
            if (trim.Edge is { } id)
            {
                var edge = GetEdge(id);
                if (EdgeMayReach(id, edge, point) &&
                    BrepCurveGeometry.SolvePoint(edge, point, new(CurvePointQuery.Intersect, edge.Tolerance, SingleResult: true))
                        is [var match, ..])
                    return EdgeHit(id, match.Parameters.Min);

                if (trim.ParameterCurve is null && TryRecoverLoopParameterCurve(face, trim, tolerance) is { } recovered)
                    trim = trim with { ParameterCurve = recovered };
            }
            if (trim.ParameterCurve is null)
                return new(BrepLoopUvLocation.Undetermined);
            trims[index] = trim;
        }

        var connected = new List<BrepTrim>(trims.Length);
        Dictionary<ICurve3d, (BrepTrim Previous, BrepTrim Next)>? gaps = null;
        for (var index = 0; index < trims.Length; index++)
        {
            var previous = trims[(index + trims.Length - 1) % trims.Length];
            var next = trims[index];
            var from = ReadLoopUvEndpoint(previous.ParameterCurve, !previous.IsReversed);
            var to = ReadLoopUvEndpoint(next.ParameterCurve, next.IsReversed);
            if (to.OffsetFrom(from).Length > resolution)
            {
                ICurve3d line = new LineSegment3d(from, to);
                (gaps ??= new(ReferenceEqualityComparer.Instance)).Add(line, (previous, next));
                connected.Add(new(null, null, false, line));
            }
            connected.Add(next);
        }

        if (FaceUvRegion.FindLoopWinding(connected, uv, resolution, uvTolerance, out var winding,
                out var boundary, out var fraction))
        {
            var trim = boundary!.Value;
            if (gaps is not null && gaps.TryGetValue(trim.ParameterCurve, out var gap))
            {
                var atPrevious = fraction <= .5;
                trim = atPrevious ? gap.Previous : gap.Next;
                fraction = atPrevious != trim.IsReversed ? 1 : 0;
            }
            else if (trim.Edge is not null)
            {
                // An exact conic spline can have a different parameterization from the authored UV curve.
                var curve = trim.ParameterCurve;
                ParameterInterval range = new(curve.DomainStart, curve.DomainEnd);
                var proxy = new BrepEdge(curve, range, null, null);
                if (BrepCurveGeometry.SolvePoint(proxy, new(uv.X, uv.Y, 0), new(SingleResult: true)) is [var hit, ..])
                    fraction = (hit.Parameters.Min - range.Min) / range.Length;
            }
            return trim.Edge is { } id ? EdgeHit(id, GetEdge(id).Interval.Evaluate(Math.Clamp(fraction, 0, 1))) :
                new(BrepLoopUvLocation.Boundary);
        }
        return winding switch
        {
            0 => default,
            1 => new(BrepLoopUvLocation.Inside, BrepLoopOrientation.Counterclockwise),
            -1 => new(BrepLoopUvLocation.Inside, BrepLoopOrientation.Clockwise),
            _ => new(BrepLoopUvLocation.Undetermined),
        };

        static BrepLoopUvClassification EdgeHit(BrepEdgeId edge, double parameter) =>
            new(BrepLoopUvLocation.Boundary, Edge: edge, EdgeParameter: parameter);
    }

    private ICurve3d? TryRecoverLoopParameterCurve(BrepFace face, BrepTrim trim, double tolerance)
    {
        if (trim.Edge is not { } id || face.ProceduralBlend is not null)
            return null;
        var edge = GetEdge(id);
        var surface = face.Surface;
        return SurfaceParameterCurves.TryRecoverFittedEdge((ISurface3d?)face.Plane ?? surface,
            new(edge.Curve, edge.Interval, trim.IsReversed), out var recovered,
            Math.Clamp(Math.Max(tolerance, edge.Tolerance), 1e-12, SurfaceParameterCurves.MaximumTolerance),
            surface.ActiveSurfaceBounds) ? (ICurve3d)recovered : null;
    }

    private BrepLoopUvClassification? FindLoopPole(BSplineSurface surface, BrepLoop loop, Point2d uv, double tolerance)
    {
        var natural = surface.ActiveSurfaceBounds;
        var touched = NearSides(uv);
        if (touched == SurfaceBoundarySides.None)
            return null;
        var poles = surface.FindSingularities() & touched;
        if (poles == SurfaceBoundarySides.None)
            return null;
        var singularTrim = false;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            for (var end = 0; end <= 1; end++)
            {
                if (!ReadCorner(trim, end != 0, out var corner) || (NearSides(corner) & poles) == 0)
                    continue;
                if (trim.Edge is { } id)
                    return new(BrepLoopUvLocation.Boundary, Edge: id, EdgeParameter: GetEdge(id).Interval.Evaluate(end));
                singularTrim = true;
            }
        }
        return singularTrim ? new(BrepLoopUvLocation.Boundary) : null;

        bool ReadCorner(BrepTrim trim, bool end, out Point2d corner)
        {
            if (trim.ParameterCurve is { } curve)
            {
                var point = ReadLoopUvEndpoint(curve, end);
                corner = new(point.X, point.Y);
                return true;
            }
            if (trim.Edge is { } id)
            {
                var edge = GetEdge(id);
                var point = edge.Curve.Evaluate(end ? edge.Interval.Max : edge.Interval.Min,
                    end ? SplineKnotSide.Left : SplineKnotSide.Right);
                if (surface.TryDropPoint(point, out var drop, mode: SurfacePointDropMode.OnSurface,
                    distanceTolerance: Math.Max(Tolerance, edge.Tolerance), preferredParameters: uv))
                {
                    corner = drop.Parameters;
                    return true;
                }
            }
            corner = default;
            return false;
        }

        SurfaceBoundarySides NearSides(Point2d point)
        {
            var sides = SurfaceBoundarySides.None;
            if (Math.Abs(point.X - natural.Min.X) <= tolerance)
                sides |= SurfaceBoundarySides.MinimumU;
            if (Math.Abs(point.Y - natural.Min.Y) <= tolerance)
                sides |= SurfaceBoundarySides.MinimumV;
            if (Math.Abs(point.X - natural.Max.X) <= tolerance)
                sides |= SurfaceBoundarySides.MaximumU;
            if (Math.Abs(point.Y - natural.Max.Y) <= tolerance)
                sides |= SurfaceBoundarySides.MaximumV;
            return sides;
        }
    }

    private static Point3d ReadLoopUvEndpoint(ICurve3d curve, bool end)
    {
        var point = curve.Evaluate(end ? curve.DomainEnd : curve.DomainStart, end ? SplineKnotSide.Left : SplineKnotSide.Right);
        return new(point.X, point.Y, 0);
    }

    private bool EdgeMayReach(BrepEdgeId id, BrepEdge edge, Point3d point)
    {
        // Prune only with a control hull or an exact support conversion.
        if (edge.Curve is not (BSplineCurve or Line3d or LineSegment3d or Circle3d or CircularArc3d or Polyline3d))
            return true;
        var bounds = GetEdgeBounds(id);
        var roundoff = 1e-12 * (1 + bounds.MaximumMagnitude);
        return !bounds.IsValid || !bounds.IsBounded || !bounds.IsDefined || bounds.Contains(point, edge.Tolerance + roundoff);
    }
}
