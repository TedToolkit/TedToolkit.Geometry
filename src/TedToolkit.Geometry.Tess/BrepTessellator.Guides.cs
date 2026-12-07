// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-tess/src/mesher/guided.rs and exact stations in mesher/edges.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

/// <summary>A station on an authored face chart or a topological edge.</summary>
public abstract record BrepMeshGuidePoint
{
    private BrepMeshGuidePoint() { }

    /// <summary>A point strictly inside the original face chart, expressed in its UV coordinates.</summary>
    public sealed record Surface(Point2d Parameters) : BrepMeshGuidePoint;

    /// <summary>A point on a shared CAD edge, expressed in the edge's original modeled parameters.</summary>
    public sealed record Edge(BrepEdgeId Id, double Parameter) : BrepMeshGuidePoint;
}

/// <summary>An ordered constraint path within one B-rep face.</summary>
public sealed record BrepMeshGuide(BrepFaceId Face, ImmutableArray<BrepMeshGuidePoint> Points);

/// <summary>An indexed B-rep mesh and the corresponding vertex chain of each supplied guide.</summary>
/// <param name="Mesh">The qualified mesh, including shared CAD edge sample indices.</param>
/// <param name="Paths">The guide chains in input order. Every pair of consecutive indices is a side of the guide's face mesh.</param>
public sealed record GuidedBrepMesh(BrepMesh Mesh, ImmutableArray<ImmutableArray<int>> Paths);

public static partial class BrepTessellator
{
    /// <summary>Meshes exact rectangular spline faces and embeds their paths in the resulting triangles.</summary>
    /// <param name="record">The portable body, with full nonperiodic spline rectangles and linear trims in edge parameter units.</param>
    /// <param name="guides">The ordered paths. A station on the chart boundary uses its CAD edge identity.</param>
    /// <param name="options">The edge sampling, facet qualification and corner normal settings.</param>
    /// <returns>The complete qualified mesh and a vertex chain per guide.</returns>
    /// <remarks>Accepts up to 64 faces and 20,000 total guide stations. The original face and CAD edge indices are retained.
    /// Requested edge stations retain the exact modeled curve point or the stored topological endpoint position.</remarks>
    /// <exception cref="ArgumentNullException">The body or options are null.</exception>
    /// <exception cref="ArgumentException">The body or a guide has invalid data.</exception>
    /// <exception cref="NotSupportedException">A chart, shared sample, constraint arrangement or final triangle cannot be qualified.</exception>
    /// <exception cref="ArithmeticException">A spatial sample cannot be evaluated within the finite range.</exception>
    public static GuidedBrepMesh TessellateWithGuides(BrepRecord record, ReadOnlySpan<BrepMeshGuide> guides,
        BrepTessellationOptions options)
    {
        ArgumentNullException.ThrowIfNull(record);
        ArgumentNullException.ThrowIfNull(options);
        if (record.Faces.IsDefaultOrEmpty || record.Faces.Length > 64 || guides.Length > 20_000)
            throw new NotSupportedException("Guided tessellation requires between one and 64 faces and at most 20,000 paths.");
        var kernel = BrepConverter.ToKernel(record);
        return new Plan(kernel, options: options, keepTriangleParameters: true).BuildGuided(record, guides, options);
    }

    private sealed partial class Plan
    {
        private const int MaximumGuideNodes = 200_000;
        private const int MaximumGuideStations = 20_000;
        private const double GuidedAreaRoundoff = 2048 * 2.2204460492503131e-16;
        private readonly Dictionary<int, SortedSet<double>> _guideStations = [];
        private bool _readAuthoredGuideTrimParameters;

        internal GuidedBrepMesh BuildGuided(BrepRecord record, ReadOnlySpan<BrepMeshGuide> guides, BrepTessellationOptions settings)
        {
            var charts = new GuideChart[record.Faces.Length];
            for (var i = 0; i < charts.Length; i++)
                charts[i] = ReadGuideChart(record, i);
            CollectGuideStations(charts, guides);
            _readAuthoredGuideTrimParameters = true;
            var source = Build(includeOpenGeometry: true, evaluateNormals: false);
            if (_snapPositions.Count != 0 || _coincident.Count != 0 || _triangleParameters is null ||
                source.Vertices.Length > MaximumGuideNodes || source.Triangles.Length == 0)
                throw new NotSupportedException("Guided tessellation requires a complete base mesh with original shared edge samples.");

            var vertices = source.Vertices.ToBuilder();
            var triangles = ImmutableArray.CreateBuilder<MeshTriangle>();
            var triangleParameters = new List<TriangleParameters>();
            var result = new ImmutableArray<int>[guides.Length];
            var total = 0;
            var offset = 0;
            for (var index = 0; index < charts.Length; index++)
            {
                var begin = offset;
                while (offset < source.Triangles.Length && source.Triangles[offset].Face == index)
                    offset++;
                if (offset == begin)
                    throw Unsupported(index, "the base mesh is missing a guided rectangle");
                var count = ConstrainFace(index, charts[index], begin, offset, guides, source,
                    vertices, triangles, triangleParameters, result, settings);
                total += count;
                if (total > MaximumGuideNodes)
                    throw Unsupported(index, "the guided plan exceeds the face-node budget");
            }
            var mesh = source with { Vertices = vertices.ToImmutable(), Triangles = triangles.ToImmutable() };
            if (settings.IncludeCornerNormals)
                mesh = EvaluateCornerNormals(body, mesh, ReadMeshOrientations(body), triangleParameters, settings.ChordTolerance);
            return new(mesh, ImmutableArray.Create(result));
        }

        private GuideChart ReadGuideChart(BrepRecord record, int index)
        {
            var id = new BrepFaceId(index);
            var face = body.GetFace(id);
            var input = record.Faces[index];
            if (face.Plane is not null || face.Loops.Length != 1 || input.Loops.Length != 1 ||
                PeriodicFaceChart.FromSurface(face.Surface) != default)
                throw Unsupported(index, "guided charts require a nonperiodic spline and one edge loop");
            var domain = face.Surface.ActiveSurfaceBounds;
            if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
                throw Unsupported(index, "guided charts require a finite positive-area spline domain");
            var loop = body.GetLoop(face.Loops[0]);
            var authored = record.Loops[input.Loops[0]];
            if (loop.Vertex is not null || loop.TrimCount != 4 || authored.Trims.Length != 4)
                throw Unsupported(index, "guided charts require four exact trim sides");

            Point2d[] corners = [domain.Min, new(domain.Max.X, domain.Min.Y), domain.Max, new(domain.Min.X, domain.Max.Y)];
            var edges = new Dictionary<BrepEdgeId, BrepTrim>();
            var sides = new HashSet<PlanarTriangulation.Side>();
            var first = default(Point2d);
            var previous = default(Point2d);
            for (var i = 0; i < 4; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge is not { } edge || !IsLinear(authored.Trims[i].ParameterCurve) || !edges.TryAdd(edge, trim))
                    throw Unsupported(index, "guided charts require unique polynomial linear edge uses");
                var interval = body.GetEdge(edge).Interval;
                var curve = trim.ParameterCurve;
                var slack = 1e-9 * Math.Max(1, Math.Max(interval.Length, interval.MaximumMagnitude));
                if (!(Math.Abs(curve.DomainStart - interval.Min) <= slack && Math.Abs(curve.DomainEnd - interval.Max) <= slack))
                    throw Unsupported(index, $"the authored UV trim spans [{curve.DomainStart:R}, {curve.DomainEnd:R}] but edge {edge.Index} spans [{interval.Min:R}, {interval.Max:R}]");

                var start = body.EvaluateParameterTrim(trim, 0);
                var end = body.EvaluateParameterTrim(trim, 1);
                var a = Array.IndexOf(corners, start);
                var b = Array.IndexOf(corners, end);
                if (a < 0 || b < 0 || Math.Abs(a - b) is not (1 or 3) ||
                    !sides.Add(PlanarTriangulation.Side.Of(a, b)) || (i > 0 && start != previous))
                    throw Unsupported(index, "linear trims must form the four sides of the full spline rectangle");
                if (i == 0)
                    first = start;
                previous = end;
            }
            if (first != previous)
                throw Unsupported(index, "the rectangular guide loop is open");
            return new(face.Surface, domain, edges);

            static bool IsLinear(CurveRecord curve) => curve switch
            {
                SplineCurve2dRecord { Degree: 1, Controls.Length: 2 } line => IsClamped(line.Knots),
                SplineCurveRecord { Degree: 1, Controls.Length: 2 } line when line.Weights.IsDefaultOrEmpty => IsClamped(line.Knots),
                SegmentRecord => true,
                _ => false,
            };

            static bool IsClamped(ImmutableArray<double> knots) =>
                knots.Length == 4 && knots[0] == knots[1] && knots[1] < knots[2] && knots[2] == knots[3];
        }

        private void CollectGuideStations(GuideChart[] charts, ReadOnlySpan<BrepMeshGuide> guides)
        {
            var total = 0;
            for (var i = 0; i < guides.Length; i++)
            {
                var guide = guides[i];
                if (guide is null || (uint)guide.Face.Index >= (uint)charts.Length || guide.Points.IsDefaultOrEmpty ||
                    guide.Points.Length < 2 || guide.Points.Length > MaximumGuideStations - total)
                    throw new ArgumentException("Every guide requires a face and two or more stations within the total station budget.", nameof(guides));
                total += guide.Points.Length;
                var chart = charts[guide.Face.Index];
                foreach (var point in guide.Points)
                    switch (point)
                    {
                        case BrepMeshGuidePoint.Surface surface when chart.ContainsInterior(surface.Parameters):
                            break;
                        case BrepMeshGuidePoint.Edge edge when chart.Edges.ContainsKey(edge.Id) && double.IsFinite(edge.Parameter) &&
                            body.GetEdge(edge.Id).Interval.Contains(edge.Parameter):
                            if (!_guideStations.TryGetValue(edge.Id.Index, out var parameters))
                                _guideStations.Add(edge.Id.Index, parameters = []);
                            parameters.Add(edge.Parameter);
                            break;
                        default:
                            throw Unsupported(guide.Face.Index, "a guide station must be in the open chart or on a named edge of the face");
                    }
            }
        }

        private int ConstrainFace(int index, GuideChart chart, int first, int past, ReadOnlySpan<BrepMeshGuide> guides,
            BrepMesh source, ImmutableArray<Coordinate3>.Builder vertices, ImmutableArray<MeshTriangle>.Builder triangles,
            List<TriangleParameters> triangleParameters, ImmutableArray<int>[] result, BrepTessellationOptions settings)
        {
            var sites = new Dictionary<Point2d, int>();
            var normalizedSites = new HashSet<Point2d>();
            var uv = new List<Point2d>();
            var normalized = ImmutableArray.CreateBuilder<Point2d>();
            var verticesOnFace = new List<int>();
            var original = ImmutableArray.CreateBuilder<PlanarMeshTriangle>(past - first);
            var doubleArea = 0d;
            for (var i = first; i < past; i++)
            {
                var triangle = source.Triangles[i];
                var corners = _triangleParameters![i];
                var a = Add(corners.A, triangle.A);
                var b = Add(corners.B, triangle.B);
                var c = Add(corners.C, triangle.C);
                original.Add(new(a, b, c));
                doubleArea += Math.Abs(normalized[b].OffsetFrom(normalized[a]).Cross(normalized[c].OffsetFrom(normalized[a])));
            }
            if (Math.Abs(doubleArea - 2) > GuidedAreaRoundoff * original.Count)
                throw Unsupported(index, "the base mesh does not cover the complete guided rectangle");

            foreach (var (edgeId, use) in chart.Edges)
            {
                var shared = _edges[edgeId.Index];
                if (shared.Vertices.IsDefaultOrEmpty || shared.Parameters is not { } parameters)
                    throw Unsupported(index, "a chart side is missing its exact edge samples");
                for (var i = 0; i < shared.Vertices.Length; i++)
                {
                    var point = ReadAuthoredGuideUv(use.ParameterCurve, parameters[i]);
                    if (!sites.TryGetValue(point, out var local) || verticesOnFace[local] != shared.Vertices[i])
                        throw Unsupported(index, "a chart side does not retain every canonical edge sample");
                }
            }
            var paths = new List<ImmutableArray<Point2d>>();
            var pathIds = new List<int>();
            for (var i = 0; i < guides.Length; i++)
            {
                var guide = guides[i];
                if (guide.Face.Index != index)
                    continue;
                var stations = ImmutableArray.CreateBuilder<Point2d>(guide.Points.Length);
                foreach (var point in guide.Points)
                    stations.Add(point is BrepMeshGuidePoint.Surface surface
                        ? chart.Normalize(surface.Parameters)
                        : ReadEdgeStation((BrepMeshGuidePoint.Edge)point));
                pathIds.Add(i);
                paths.Add(stations.MoveToImmutable());
            }
            if (!PlanarMeshTessellator.TryConstrainPaths(new(normalized.ToImmutable(), original.MoveToImmutable()),
                System.Runtime.InteropServices.CollectionsMarshal.AsSpan(paths), out var constrained))
                throw Unsupported(index, "the bounded guide arrangement could not be embedded");

            var samples = new GuideSample[constrained.Mesh.Vertices.Length];
            var originalCount = uv.Count;
            for (var i = 0; i < samples.Length; i++)
            {
                if (i >= originalCount)
                {
                    var point = constrained.Mesh.Vertices[i];
                    var native = chart.Denormalize(point);
                    if (!(point.X is > 0 and < 1 && point.Y is > 0 and < 1 && chart.ContainsInterior(native)))
                        throw Unsupported(index, "the arrangement inserted an unshared boundary point");
                    uv.Add(native);
                    var added = ReadGuideSample(chart.Surface, native);
                    verticesOnFace.Add(vertices.Count);
                    vertices.Add(new(added.Point.X, added.Point.Y, added.Point.Z));
                    samples[i] = added;
                }
                else
                {
                    var actual = vertices[verticesOnFace[i]];
                    samples[i] = ReadGuideSample(chart.Surface, uv[i]) with { Point = new(actual.X, actual.Y, actual.Z) };
                }
            }
            foreach (var (a, b, c) in constrained.Mesh.Triangles)
            {
                var parameters = new TriangleParameters(uv[a], uv[b], uv[c]);
                if (!QualifyGuideCell(chart.Surface, parameters, samples[a], samples[b], samples[c], settings))
                    throw Unsupported(index, "the guide arrangement requires further model-space facet refinement");
                triangles.Add(new(verticesOnFace[a], verticesOnFace[b], verticesOnFace[c], index));
                triangleParameters.Add(parameters);
            }
            for (var i = 0; i < pathIds.Count; i++)
                result[pathIds[i]] = [.. constrained.Paths[i].Select(node => verticesOnFace[node])];
            return samples.Length;

            int Add(Point2d point, int vertex)
            {
                if (sites.TryGetValue(point, out var prior))
                {
                    if (vertices[verticesOnFace[prior]] != vertices[vertex])
                        throw Unsupported(index, "coincident chart parameters have different spatial witnesses");
                    return prior;
                }
                var id = uv.Count;
                sites.Add(point, id);
                uv.Add(point);
                var unit = chart.Normalize(point);
                if (!normalizedSites.Add(unit))
                    throw Unsupported(index, "normalizing the chart merges two distinct source nodes");
                normalized.Add(unit);
                verticesOnFace.Add(vertex);
                return id;
            }

            Point2d ReadEdgeStation(BrepMeshGuidePoint.Edge point)
            {
                var edge = _edges[point.Id.Index];
                var station = edge.Parameters is { } parameters ? Array.BinarySearch(parameters, point.Parameter) : -1;
                if (station < 0)
                    throw Unsupported(index, "an exact edge station is absent from the shared mesh");
                var trim = chart.Edges[point.Id];
                var native = ReadAuthoredGuideUv(trim.ParameterCurve, point.Parameter);
                if (!sites.TryGetValue(native, out var local) || verticesOnFace[local] != edge.Vertices[station])
                    throw Unsupported(index, "the guide station lost its canonical edge node on this face");

                var modeled = body.GetEdge(point.Id);
                var atEnd = point.Parameter == modeled.Interval.Max;
                var endpoint = atEnd ? modeled.EndVertex : point.Parameter == modeled.Interval.Min ? modeled.StartVertex : null;
                var expected = endpoint is { } vertex ? body.GetVertex(vertex).Point :
                    modeled.Curve.Evaluate(point.Parameter, atEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
                if (!expected.IsFinite || source.Vertices[edge.Vertices[station]] != new Coordinate3(expected.X, expected.Y, expected.Z))
                    throw Unsupported(index, "the guide station does not retain its exact modeled edge or endpoint position");
                return normalized[local];
            }
        }

        private Point2d ReadGuidedBoundaryUv(BrepFaceId face, BrepTrim trim, double parameter, int meshVertex)
        {
            var uv = ReadAuthoredGuideUv(trim.ParameterCurve, parameter);
            var lift = body.GetFace(face).Surface.Evaluate(uv.X, uv.Y);
            var point = _vertices[meshVertex];
            var distance = lift.OffsetFrom(new(point.X, point.Y, point.Z)).Length;
            var edge = trim.Edge!.Value;
            var reach = Math.Max(10 * options!.ChordTolerance, 1e-6) + body.GetEdge(edge).Tolerance;
            if (!double.IsFinite(distance) || distance > reach)
                throw Unsupported(face.Index, $"the authored UV trim lifts off the edge {edge.Index} at parameter {parameter:R}");
            return uv;
        }

        private static Point2d ReadAuthoredGuideUv(ICurve3d curve, double parameter)
        {
            // The trim uses the intrinsic edge parameter. Reversal changes only the traversal order.
            var t = Math.Clamp(parameter, curve.DomainStart, curve.DomainEnd);
            var side = t == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            if (curve is ICurve2d planar)
                return planar.Evaluate(t, side);
            var point = curve.Evaluate(t, side);
            return new(point.X, point.Y);
        }

        private static GuideSample ReadGuideSample(BSplineSurface surface, Point2d uv)
        {
            var (point, du, dv) = ReadGuideDerivatives(surface, uv);
            SurfaceMeshSizing.TryNormal(du, dv, out var normal);
            return new(point, normal);
        }

        private static (Point3d Point, Vector3d Du, Vector3d Dv) ReadGuideDerivatives(BSplineSurface surface, Point2d uv)
        {
            var (point, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            if (!point.IsFinite || !du.IsFinite || !dv.IsFinite)
                throw new ArithmeticException("A guided spline sample is outside the finite range.");
            return (point, du, dv);
        }

        private static bool QualifyGuideCell(BSplineSurface surface, TriangleParameters uv, GuideSample a, GuideSample b, GuideSample c,
            BrepTessellationOptions settings)
        {
            ReadOnlySpan<(double A, double B, double C)> tests = [(1d / 3, 1d / 3, 1d / 3), (.5, .5, 0), (0, .5, .5), (.5, 0, .5)];
            var worst = 0d;
            foreach (var (x, y, z) in tests)
            {
                var (point, du, dv) = ReadGuideDerivatives(surface,
                    new(x * uv.A.X + y * uv.B.X + z * uv.C.X, x * uv.A.Y + y * uv.B.Y + z * uv.C.Y));
                var chord = a.Point.OffsetFrom(default).Scale(x).Add(b.Point.OffsetFrom(default).Scale(y)).Add(c.Point.OffsetFrom(default).Scale(z));
                var offset = point.OffsetFrom(chord.AsPoint());
                // The native interior check uses the raw derivative cross product, unlike the corner normal.
                var cross = du.Cross(dv);
                var magnitude = Math.Sqrt(cross.LengthSquared);
                var departure = magnitude > 1e-9 && double.IsFinite(magnitude)
                    ? Math.Abs(cross.Divide(magnitude).Dot(offset)) : offset.Length;
                if (!double.IsFinite(departure) || departure > settings.ChordTolerance)
                    return false;
                worst = Math.Max(worst, departure);
            }
            if (settings.FacetAngleRadians is not { } limit || worst <= settings.ChordTolerance * .001)
                return true;
            var spread = Math.Min(a.Normal.Dot(b.Normal), Math.Min(b.Normal.Dot(c.Normal), c.Normal.Dot(a.Normal)));
            return Math.Acos(Math.Clamp(spread, -1, 1)) <= limit;
        }

        private sealed record GuideChart(BSplineSurface Surface, Bounds2d Domain, Dictionary<BrepEdgeId, BrepTrim> Edges)
        {
            internal bool ContainsInterior(Point2d p) =>
                p.X > Domain.Min.X && p.X < Domain.Max.X && p.Y > Domain.Min.Y && p.Y < Domain.Max.Y;

            internal Point2d Normalize(Point2d p) =>
                new((p.X - Domain.Min.X) / Domain.Width, (p.Y - Domain.Min.Y) / Domain.Height);

            internal Point2d Denormalize(Point2d p) =>
                new(Domain.Min.X + p.X * Domain.Width, Domain.Min.Y + p.Y * Domain.Height);
        }

        private readonly record struct GuideSample(Point3d Point, Vector3d Normal);
    }
}
