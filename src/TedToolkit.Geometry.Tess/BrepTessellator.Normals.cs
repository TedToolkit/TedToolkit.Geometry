// Adapts evaluated face normals and singular corner normals in solidcore-tess/src/plan.rs and pole.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

/// <summary>Identifies why the mesher used incident facets to resolve a corner normal.</summary>
public enum PoleNormalFallbackReason
{
    /// <summary>The evaluator found no collapsed parameter direction at the singularity.</summary>
    NoCollapsedDirection,
    /// <summary>The triangle had no other corner from which to determine an approach direction.</summary>
    NoApproachDirection,
    /// <summary>The evaluator could not certify a directional limit along the triangle's approach.</summary>
    IndeterminateLimit,
}

/// <summary>Describes an area-weighted corner normal fallback at a welded mesh vertex of a face.</summary>
/// <param name="Face">The zero-based source face index.</param>
/// <param name="Vertex">The index in <see cref="BrepMesh.Vertices"/>.</param>
/// <param name="Parameters">The distinct singular corner coordinates in the face's chart.</param>
/// <param name="Reason">The first refusal at this face and vertex.</param>
/// <param name="Resolved">Whether the oriented facets supplied a unit normal.</param>
public readonly record struct BrepPoleNormalFallback(int Face, int Vertex, ImmutableArray<Point2d> Parameters,
    PoleNormalFallbackReason Reason, bool Resolved);

public static partial class BrepTessellator
{
    internal readonly record struct TriangleParameters(Point2d A, Point2d B, Point2d C)
    {
        internal static TriangleParameters Ordered(Point2d a, Point2d b, Point2d c, bool reverse) =>
            reverse ? new(a, c, b) : new(a, b, c);
    }

    internal static BrepMesh EvaluateCornerNormals(Brep body, BrepMesh mesh, int[] orientations,
        IReadOnlyList<TriangleParameters> triangleParameters, double chordTolerance, CancellationToken cancellationToken = default)
    {
        var results = new MeshTriangleNormals[mesh.Triangles.Length];
        var poleReports = ImmutableArray.CreateBuilder<BrepPoleNormalFallback>();
        for (var first = 0; first < results.Length;)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = mesh.Triangles[first].Face;
            var past = first + 1;
            while (past < results.Length && mesh.Triangles[past].Face == face)
                past++;
            EvaluateFace(first, past, new(face), orientations[face] < 0);
            first = past;
        }
        return mesh with { CornerNormals = ImmutableArray.Create(results), PoleNormalFallbacks = poleReports.ToImmutable() };

        void EvaluateFace(int first, int past, BrepFaceId id, bool reverse)
        {
            var face = body.GetFace(id);
            var sign = reverse ? -1d : 1d;
            if (face.Plane is { } plane && SurfaceMeshSizing.TryNormal(plane.AxisU, plane.AxisV, out var planeNormal))
            {
                var normal = planeNormal.Scale(sign);
                results.AsSpan(first, past - first).Fill(new(normal, normal, normal));
                return;
            }

            var surface = face.Surface;
            var periodic = PeriodicFaceChart.FromSurface(surface);
            var bounds = surface.ActiveSurfaceBounds;
            // The spline chart can retain an exact periodic apex when its analytic label is absent.
            var turningPole = face.SurfaceLabel is null or ConeFaceLabel
                ? ReadTurningPeriodicPole(surface, periodic, bounds) : null;
            List<(int Triangle, int Corner, Vector3d Normal)>? turningNormals = null;
            var poleTurns = false;
            var poles = new List<(Point2d Parameters, double Tolerance)>();
            foreach (var loopId in face.Loops)
            {
                var loop = body.GetLoop(loopId);
                for (var k = 0; k < loop.TrimCount; k++)
                {
                    var trim = body.GetLoopTrim(new(id, false), loopId, k);
                    var vertex = trim.SingularVertex;
                    if (trim.Edge is { } edge)
                    {
                        var spatial = body.GetEdge(edge);
                        vertex = trim.IsReversed ? spatial.EndVertex : spatial.StartVertex;
                    }
                    if (vertex is { } start && body.GetVertex(start).Tolerance is > 0 and var reach)
                        poles.Add((body.EvaluateParameterTrim(trim, 0), reach));
                }
            }
            Func<Point2d, SurfaceParameterAxis, bool>? collapsed = null;
            var cache = new Dictionary<Point2d, NormalSite>();
            var fallback = new Dictionary<int, PoleFallback>();
            for (var i = first; i < past; i++)
            {
                var q = triangleParameters[i];
                var a = Site(q.A);
                var b = Site(q.B);
                var c = Site(q.C);
                var t = mesh.Triangles[i];
                results[i] = new(Corner(t.A, a, b, c, i, 0), Corner(t.B, b, c, a, i, 1), Corner(t.C, c, a, b, i, 2));
            }
            if (poleTurns && turningNormals is not null)
                foreach (var (triangle, corner, normal) in turningNormals)
                    results[triangle] = corner switch
                    {
                        0 => results[triangle] with { A = normal },
                        1 => results[triangle] with { B = normal },
                        _ => results[triangle] with { C = normal },
                    };
            if (fallback.Count == 0)
                return;

            // A vertex with an indeterminate limit uses the oriented area sum on this face.
            for (var i = first; i < past; i++)
            {
                var t = mesh.Triangles[i];
                var (a, b, c) = (mesh.Vertices[t.A], mesh.Vertices[t.B], mesh.Vertices[t.C]);
                var cross = new Vector3d(b.X - a.X, b.Y - a.Y, b.Z - a.Z).Cross(new(c.X - a.X, c.Y - a.Y, c.Z - a.Z));
                var q = triangleParameters[i];
                Accumulate(t.A, q.A, cross);
                Accumulate(t.B, q.B, cross);
                Accumulate(t.C, q.C, cross);
            }
            foreach (var (index, entry) in fallback.OrderBy(entry => entry.Key))
            {
                entry.Unit = entry.Sum.TryNormalizeDirection(out var unit) ? unit : null;
                poleReports.Add(new(id.Index, index, [.. entry.Parameters.OrderBy(p => p.X).ThenBy(p => p.Y)],
                    entry.Reason, entry.Unit.HasValue));
            }
            for (var i = first; i < past; i++)
            {
                var t = mesh.Triangles[i];
                var n = results[i];
                results[i] = new(Averaged(t.A, n.A), Averaged(t.B, n.B), Averaged(t.C, n.C));
            }

            NormalSite Site(Point2d parameters)
            {
                if (cache.TryGetValue(parameters, out var found))
                    return found;
                NormalSite site;
                try
                {
                    site = EvaluateSite(parameters);
                }
                catch (ArithmeticException)
                {
                    site = new(parameters, null, false, false);
                }
                cache.Add(parameters, site);
                return site;
            }

            NormalSite EvaluateSite(Point2d parameters)
            {
                var uv = Wrap(parameters);
                var (_, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
                var regularU = du.Length * bounds.U.Length;
                var regularV = dv.Length * bounds.V.Length;
                var floor = 64 * (double.BitIncrement(1) - 1) * Math.Max(regularU, regularV);
                if (Math.Min(regularU, regularV) > floor && UnitCross(du, dv, out var unit))
                    return new(parameters, unit, false, false);
                collapsed ??= SurfaceChartPoles.DirectionalClassifier(surface, chordTolerance, poles, periodic);
                var freeU = collapsed(uv, SurfaceParameterAxis.U);
                var freeV = collapsed(uv, SurfaceParameterAxis.V);
                Vector3d? limit = null;
                if (freeU != freeV)
                {
                    var jet = surface.EvaluateJet(uv.X, uv.Y);
                    if (freeU && UnitCross(jet.DerivativeUV.Scale(uv.Y == bounds.Max.Y ? -1 : 1), dv, out unit) ||
                        freeV && UnitCross(du.Scale(uv.X == bounds.Max.X ? -1 : 1), jet.DerivativeUV, out unit))
                        limit = unit;
                }
                return new(parameters, limit, freeU, freeV);
            }

            Vector3d? Corner(int index, NormalSite at, NormalSite b, NormalSite c, int triangle, int corner)
            {
                if (at.Unit is { } normal)
                {
                    if (turningPole is { } pole && mesh.Vertices[index] == pole.Position && pole.Contains(at))
                        ReadTurningNormal(pole, at, b, c, normal, triangle, corner);
                    return normal.Scale(sign);
                }
                if (!at.IsPole)
                    return Unresolved(index, PoleNormalFallbackReason.NoCollapsedDirection);
                if (b.NeedsPoleLimit && c.NeedsPoleLimit)
                    return Unresolved(index, PoleNormalFallbackReason.NoApproachDirection);
                var (uv, direction) = ReadApproach(at, b, c, b.NeedsPoleLimit, c.NeedsPoleLimit);
                var collapsed = (at.FreeU ? SurfaceSingularDirections.U : SurfaceSingularDirections.None) |
                                (at.FreeV ? SurfaceSingularDirections.V : SurfaceSingularDirections.None);
                return SplineDirectionalNormal.TryLimit(surface, uv, direction, collapsed, out normal, out _)
                    ? normal.Scale(sign) : Unresolved(index, direction == default
                        ? PoleNormalFallbackReason.NoApproachDirection : PoleNormalFallbackReason.IndeterminateLimit);
            }

            void ReadTurningNormal(TurningPeriodicPole pole, NormalSite at, NormalSite b, NormalSite c, Vector3d current,
                int triangle, int corner)
            {
                var firstAtPole = pole.Contains(b);
                var secondAtPole = pole.Contains(c);
                if (firstAtPole && secondAtPole)
                    return;
                var (uv, direction) = ReadApproach(at, b, c, firstAtPole, secondAtPole);
                var collapsed = pole.AlongU ? SurfaceSingularDirections.U : SurfaceSingularDirections.V;
                if (!SplineDirectionalNormal.TryLimit(surface, uv, direction, collapsed, out var normal, out var order) || order != 1)
                    return;
                // Like SolidCore's split_turning, switch the whole pole once a corner's direction really changes.
                poleTurns |= normal.Subtract(current).Length > 1e-6;
                (turningNormals ??= []).Add((triangle, corner, normal.Scale(sign)));
            }

            (Point2d Foot, Vector2d Direction) ReadApproach(NormalSite at, NormalSite b, NormalSite c,
                bool firstAtPole, bool secondAtPole)
            {
                var target = firstAtPole ? c.Parameters : secondAtPole ? b.Parameters : new Point2d(
                    double.Lerp(b.Parameters.X, at.FreeU ? PeriodicFaceChart.NearestCopy(c.Parameters.X, b.Parameters.X, periodic.UPeriod) : c.Parameters.X, .5),
                    double.Lerp(b.Parameters.Y, !at.FreeU ? PeriodicFaceChart.NearestCopy(c.Parameters.Y, b.Parameters.Y, periodic.VPeriod) : c.Parameters.Y, .5));
                var start = at.FreeU ? at.Parameters with { X = target.X } : at.Parameters with { Y = target.Y };
                return (Wrap(start), target.OffsetFrom(start));
            }

            Vector3d? Unresolved(int index, PoleNormalFallbackReason reason)
            {
                if (!fallback.ContainsKey(index))
                    fallback.Add(index, new(reason));
                return null;
            }

            void Accumulate(int index, Point2d parameters, Vector3d cross)
            {
                if (fallback.TryGetValue(index, out var entry))
                {
                    entry.Sum = entry.Sum.Add(cross);
                    if (Site(parameters).Unit is null)
                        entry.Parameters.Add(parameters);
                }
            }

            Vector3d? Averaged(int index, Vector3d? current) => fallback.TryGetValue(index, out var entry) ? entry.Unit : current;

            Point2d Wrap(Point2d parameters)
            {
                var uv = periodic.Wrap(parameters, bounds);
                return new(bounds.U.Clamp(uv.X), bounds.V.Clamp(uv.Y));
            }
        }
    }

    private static TurningPeriodicPole? ReadTurningPeriodicPole(BSplineSurface surface, PeriodicFaceChart periodic, Bounds2d bounds)
    {
        var alongU = periodic.UPeriod > 0;
        var alongV = periodic.VPeriod > 0;
        if (alongU == alongV)
            return null;
        var across = alongU ? bounds.V : bounds.U;
        var first = ReadCollapsedBoundaryRow(surface, alongU, atEnd: false, across.Min);
        var last = ReadCollapsedBoundaryRow(surface, alongU, atEnd: true, across.Max);
        if (first.HasValue == last.HasValue)
            return null;
        return first is { } start ? new(alongU, across.Min, start) : new(alongU, across.Max, last!.Value);
    }

    private static Coordinate3? ReadCollapsedBoundaryRow(BSplineSurface surface, bool alongU, bool atEnd, double across)
    {
        var knots = alongU ? surface.KnotsV : surface.KnotsU;
        if ((atEnd ? knots[^1] : knots[0]) != across)
            return null;

        var count = alongU ? surface.ControlPointCountU : surface.ControlPointCountV;
        var width = alongU ? surface.ControlPointCountV : surface.ControlPointCountU;
        var stride = alongU ? width : 1;
        var first = !atEnd ? 0 : alongU ? width - 1 : (width - 1) * count;
        var controls = surface.ControlPoints;
        var point = controls[first];
        for (var i = 1; i < count; i++)
            if (controls[first + i * stride] != point)
                return null;
        return new(point.X, point.Y, point.Z);
    }

    private static bool UnitCross(Vector3d a, Vector3d b, out Vector3d normal)
    {
        normal = default;
        if (!a.TryNormalizeDirection(out var x) || !b.TryNormalizeDirection(out var y))
            return false;
        var cross = x.Cross(y);
        return cross.Length > 1e-10 && cross.TryNormalizeDirection(out normal);
    }

    private readonly record struct NormalSite(Point2d Parameters, Vector3d? Unit, bool FreeU, bool FreeV)
    {
        internal bool IsPole => FreeU || FreeV;
        internal bool NeedsPoleLimit => IsPole && Unit is null;
    }

    private readonly record struct TurningPeriodicPole(bool AlongU, double Parameter, Coordinate3 Position)
    {
        internal bool Contains(NormalSite site) => AlongU
            ? site.FreeU && !site.FreeV && site.Parameters.Y == Parameter
            : site.FreeV && !site.FreeU && site.Parameters.X == Parameter;
    }

    private sealed class PoleFallback(PoleNormalFallbackReason reason)
    {
        internal PoleNormalFallbackReason Reason { get; } = reason;
        internal HashSet<Point2d> Parameters { get; } = [];
        internal Vector3d Sum { get; set; }
        internal Vector3d? Unit { get; set; }
    }
}
