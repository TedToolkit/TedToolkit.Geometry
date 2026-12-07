// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts triangle-line clipping and pole termination in solidcore-tess/src/iso.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

/// <summary>A connected run of a constant-parameter line on a tessellated face.</summary>
/// <param name="Face">The index of the source face.</param>
/// <param name="Axis">The parameter held constant.</param>
/// <param name="Parameter">The constant value in the lifted triangle chart.</param>
/// <param name="Points">The piecewise-linear points on the mesh in increasing order of the varying parameter.</param>
public readonly record struct BrepIsoparametricPolyline(int Face, SurfaceParameterAxis Axis, double Parameter,
    ImmutableArray<Point3d> Points);

public static partial class BrepTessellator
{
    /// <summary>The maximum number of interior lines requested in either direction of a face.</summary>
    public const int MaximumIsoparametricLinesPerAxis = 1024;

    /// <summary>Samples evenly spaced interior parameter lines on the triangles of each B-rep face.</summary>
    /// <param name="record">The portable body and its authored face charts.</param>
    /// <param name="uCount">The number of lines at constant U on each face.</param>
    /// <param name="vCount">The number of lines at constant V on each face.</param>
    /// <param name="options">The shared edge and face sampling criteria used to build the triangles.</param>
    /// <returns>Polyline runs in face order, with constant U followed by constant V within each face.</returns>
    /// <remarks>Lines stop at the meshed boundary, including holes. Unmeshable faces contribute no lines.
    /// Points are interpolated on mesh triangles.
    /// Use an isocurve on the spline surface for exact geometry or measurements.</remarks>
    /// <exception cref="ArgumentNullException">The record or options are null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A line count is outside zero through 1,024.</exception>
    /// <exception cref="ArgumentException">The body cannot be reconstructed.</exception>
    public static ImmutableArray<BrepIsoparametricPolyline> GetIsoparametricPolylines(BrepRecord record, int uCount, int vCount,
        BrepTessellationOptions options)
    {
        ArgumentNullException.ThrowIfNull(record);
        ArgumentNullException.ThrowIfNull(options);
        ArgumentOutOfRangeException.ThrowIfNegative(uCount);
        ArgumentOutOfRangeException.ThrowIfNegative(vCount);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(uCount, MaximumIsoparametricLinesPerAxis);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(vCount, MaximumIsoparametricLinesPerAxis);
        if (uCount == 0 && vCount == 0)
            return [];
        return CreateAvailablePlan(record, options, keepTriangleParameters: true)
            .ReadIsoparametricPolylines(uCount, vCount, options.ChordTolerance);
    }

    private sealed partial class Plan
    {
        internal ImmutableArray<BrepIsoparametricPolyline> ReadIsoparametricPolylines(int uCount, int vCount, double reach)
        {
            var mesh = Build(includeOpenGeometry: true, allowEmptyFaces: true);
            var result = ImmutableArray.CreateBuilder<BrepIsoparametricPolyline>();
            for (var first = 0; first < mesh.Triangles.Length;)
            {
                var index = mesh.Triangles[first].Face;
                var past = first + 1;
                while (past < mesh.Triangles.Length && mesh.Triangles[past].Face == index)
                    past++;
                ReadFace(index, first, past);
                first = past;
            }
            return result.ToImmutable();

            void ReadFace(int index, int first, int past)
            {
                var face = body.GetFace(new(index));
                var domain = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
                var periods = PeriodicFaceChart.FromSurface(face.Surface);
                var poles = new SurfaceChartPoles(face.Surface, periods, allowRoundoff: true);
                var ids = new Dictionary<(int Vertex, Point2d Parameters), int>();
                var nodes = new List<IsoparametricNode>();
                var triangles = new List<(int A, int B, int C)>();
                for (var i = first; i < past; i++)
                {
                    var t = mesh.Triangles[i];
                    var uv = _triangleParameters![i];
                    triangles.Add((GetNode(t.A, uv.A), GetNode(t.B, uv.B), GetNode(t.C, uv.C)));
                }
                var chart = Bounds2d.Empty;
                foreach (var node in nodes)
                    chart = chart.Include(node.Parameters);
                ReadAxis(uCount, true, domain.U, chart.U, periods.UPeriod);
                ReadAxis(vCount, false, domain.V, chart.V, periods.VPeriod);

                int GetNode(int vertex, Point2d uv)
                {
                    // One spatial vertex can have several independent uses across a seam or pole.
                    if (ids.TryGetValue((vertex, uv), out var id))
                        return id;
                    var point = mesh.Vertices[vertex];
                    id = nodes.Count;
                    ids.Add((vertex, uv), id);
                    nodes.Add(new(uv, new(point.X, point.Y, point.Z)));
                    return id;
                }

                void ReadAxis(int count, bool constantU, ParameterInterval nominal, ParameterInterval covered, double period)
                {
                    var axis = constantU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
                    for (var i = 1; i <= count; i++)
                    {
                        var parameter = nominal.Evaluate(i / (count + 1d));
                        if (period <= 0 || !double.IsFinite(period))
                        {
                            ReadLine(parameter);
                            continue;
                        }
                        var start = parameter + period * Math.Ceiling((covered.Min - parameter) / period);
                        for (var copy = 0; copy < 8; copy++)
                        {
                            var lifted = start + period * copy;
                            if (!(lifted < covered.Max))
                                break;
                            ReadLine(lifted);
                        }
                    }

                    void ReadLine(double parameter)
                    {
                        foreach (var line in SliceIsoparametricLine(nodes, triangles, constantU, parameter,
                                     uv => poles.TryClassify(uv, axis, reach, out var collapsed) && collapsed))
                            result.Add(new(index, axis, parameter, line));
                    }
                }
            }
        }
    }

    internal readonly record struct IsoparametricNode(Point2d Parameters, Point3d Point);

    internal static ImmutableArray<ImmutableArray<Point3d>> SliceIsoparametricLine(IReadOnlyList<IsoparametricNode> nodes,
        IReadOnlyList<(int A, int B, int C)> triangles, bool constantU, double parameter, Func<Point2d, bool> isPole)
    {
        var pieces = new List<(LineCrossing Start, LineCrossing End)>();
        Span<LineCrossing> hits = stackalloc LineCrossing[3];
        foreach (var (a, b, c) in triangles)
        {
            var count = 0;
            if (Intersect(a, b) is { } ab)
                hits[count++] = ab;
            if (Intersect(b, c) is { } bc)
                hits[count++] = bc;
            if (Intersect(c, a) is { } ca)
                hits[count++] = ca;
            if (count != 2 || hits[0].Along == hits[1].Along)
                continue;
            pieces.Add(hits[0].Along < hits[1].Along ? (hits[0], hits[1]) : (hits[1], hits[0]));
        }

        var ordered = pieces.OrderBy(piece => piece.Start.Along).ToArray();
        var starts = Enumerable.Range(0, ordered.Length).ToLookup(index => ordered[index].Start.Side);
        var ends = ordered.Select(piece => piece.End.Side).ToHashSet();
        var used = new bool[ordered.Length];
        var result = ImmutableArray.CreateBuilder<ImmutableArray<Point3d>>();
        for (var i = 0; i < ordered.Length; i++)
        {
            if (used[i] || ends.Contains(ordered[i].Start.Side))
                continue;
            var line = ImmutableArray.CreateBuilder<Point3d>();
            var head = ordered[i].Start;
            AppendPole(head, atEnd: false);
            Append(head.Point);
            var next = i;
            while (next >= 0)
            {
                used[next] = true;
                var tail = ordered[next].End;
                Append(tail.Point);
                next = starts[tail.Side].FirstOrDefault(index => !used[index], -1);
                if (next < 0)
                    AppendPole(tail, atEnd: true);
            }
            if (line.Count >= 2)
                result.Add(line.ToImmutable());

            void Append(Point3d point)
            {
                if (line.Count == 0 || line[^1] != point)
                    line.Add(point);
            }

            void AppendPole(LineCrossing crossing, bool atEnd)
            {
                if (TryPole(crossing.Side.First, crossing.Along, atEnd) is { } first)
                    Append(first);
                else if (crossing.Side.Second >= 0 && TryPole(crossing.Side.Second, crossing.Along, atEnd) is { } second)
                    Append(second);
            }
        }
        return result.ToImmutable();

        LineCrossing? Intersect(int first, int second)
        {
            if (first > second)
                (first, second) = (second, first);
            var a = nodes[first];
            var b = nodes[second];
            var x = SnapToLine(Constant(a.Parameters));
            var y = SnapToLine(Constant(b.Parameters));
            // The half-open rule owns a side coincident with the cut once.
            if ((x <= parameter) == (y <= parameter))
                return null;
            if (x == parameter)
                return new(Along(a.Parameters), (first, -1), a.Point);
            if (y == parameter)
                return new(Along(b.Parameters), (second, -1), b.Point);
            var t = (parameter - x) / (y - x);
            var along = double.Lerp(Along(a.Parameters), Along(b.Parameters), t);
            return new(along, (first, second), a.Point.Along(b.Point.OffsetFrom(a.Point), t));
        }

        // An evenly spaced parameter and a grid node can represent the same station at adjacent doubles.
        // Snap before deciding ownership so triangles share a node even when their local winding differs.
        double SnapToLine(double value) =>
            Math.Abs(value - parameter) <= CertifiedGeometry.Gamma(4) * Math.Max(Math.Abs(value), Math.Abs(parameter))
                ? parameter : value;

        Point3d? TryPole(int index, double along, bool atEnd)
        {
            var node = nodes[index];
            var station = Along(node.Parameters);
            return (atEnd ? station >= along : station <= along) && isPole(node.Parameters) ? node.Point : null;
        }

        double Constant(Point2d uv) => constantU ? uv.X : uv.Y;
        double Along(Point2d uv) => constantU ? uv.Y : uv.X;
    }

    private readonly record struct LineCrossing(double Along, (int First, int Second) Side, Point3d Point);
}
