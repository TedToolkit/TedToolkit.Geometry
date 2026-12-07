// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sheet_of and its parameter partition in SolidCore's topology/brep/sheet.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Cuts a tensor-product spline into a sheet with one face per UV grid cell.</summary>
    /// <param name="surface">The polynomial or rational spline to split.</param>
    /// <param name="uCuts">Strictly increasing cuts in the interior of the active U interval.</param>
    /// <param name="vCuts">Strictly increasing cuts in the interior of the active V interval.</param>
    /// <param name="tolerance">The finite nonnegative distance for coincident exterior seams and collapsed edges.</param>
    /// <returns>A sheet in the original chart, with faces ordered first by U interval, then by V interval.</returns>
    /// <remarks>Adjacent cells share their edge. Closed exterior boundaries can share a seam, and a collapsed side is a singular trim.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A cut or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The grid or its geometry exceeds the supported numerical range.</exception>
    public static Brep CreateSplineSheetGrid(BSplineSurface surface, ReadOnlySpan<double> uCuts, ReadOnlySpan<double> vCuts,
        double tolerance = Brep.DefaultTolerance)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!(double.IsFinite(tolerance) && tolerance >= 0))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var box = surface.ActiveSurfaceBounds;
        ValidateGridCuts(uCuts, box.U, nameof(uCuts));
        ValidateGridCuts(vCuts, box.V, nameof(vCuts));
        if ((uCuts.Length + 2L) * (vCuts.Length + 2L) > Array.MaxLength ||
            2 * (uCuts.Length + 1L) * (vCuts.Length + 1L) > Array.MaxLength)
            throw new ArithmeticException("The sheet grid exceeds the supported size.");
        double[] u = [box.Min.X, .. uCuts, box.Max.X];
        double[] v = [box.Min.Y, .. vCuts, box.Max.Y];
        return new SplineSheetGridBuilder(surface, u, v, tolerance).Build();
    }

    private static void ValidateGridCuts(ReadOnlySpan<double> cuts, ParameterInterval range, string name)
    {
        var previous = range.Min;
        foreach (var at in cuts)
        {
            if (!(at > previous && at < range.Max))
                throw new ArgumentOutOfRangeException(name, "The cuts must be strictly increasing inside the active interval.");
            previous = at;
        }
    }

    private sealed class SplineSheetGridBuilder(BSplineSurface source, double[] u, double[] v, double tolerance)
    {
        private readonly int _columns = u.Length - 1;
        private readonly int _rows = v.Length - 1;
        private readonly int[] _parents = Enumerable.Range(0, u.Length * v.Length).ToArray();
        private readonly List<BrepVertex> _vertices = [];
        private readonly List<BrepEdge> _edges = [];

        internal Brep Build()
        {
            var patches = SplitPatches();
            var horizontal = new GridEdge[_columns * v.Length];
            var vertical = new GridEdge[u.Length * _rows];
            for (var i = 0; i < _columns; i++)
                for (var j = 0; j <= _rows; j++)
                {
                    var patch = patches[i * _rows + Math.Min(j, _rows - 1)];
                    horizontal[i * v.Length + j] = ReadEdge(patch.CreateIsoCurveAtV(v[j]), Corner(i, j), Corner(i + 1, j));
                }
            for (var i = 0; i <= _columns; i++)
                for (var j = 0; j < _rows; j++)
                {
                    var patch = patches[Math.Min(i, _columns - 1) * _rows + j];
                    vertical[i * _rows + j] = ReadEdge(patch.CreateIsoCurveAtU(u[i]), Corner(i, j), Corner(i, j + 1));
                }

            var seamU = ReadSeam(alongU: true);
            var seamV = ReadSeam(alongU: false);
            if (seamU.HasValue)
                for (var j = 0; j <= _rows; j++)
                    Weld(Corner(0, j), Corner(_columns, j));
            if (seamV.HasValue)
                for (var i = 0; i <= _columns; i++)
                    Weld(Corner(i, 0), Corner(i, _rows));

            var ids = MakeVertices();
            for (var i = 0; i < _columns; i++)
                for (var j = 0; j <= _rows; j++)
                {
                    var index = i * v.Length + j;
                    horizontal[index] = j == _rows && seamV.HasValue ? horizontal[i * v.Length] :
                        AddEdge(horizontal[index], ids, j == 0 ? seamV.GetValueOrDefault() : 0);
                }
            for (var i = 0; i <= _columns; i++)
                for (var j = 0; j < _rows; j++)
                {
                    var index = i * _rows + j;
                    vertical[index] = i == _columns && seamU.HasValue ? vertical[j] :
                        AddEdge(vertical[index], ids, i == 0 ? seamU.GetValueOrDefault() : 0);
                }

            var faces = new BrepFace[patches.Length];
            var loops = new BrepLoop[patches.Length];
            var uses = new BrepFaceUse[2 * patches.Length];
            for (var i = 0; i < _columns; i++)
                for (var j = 0; j < _rows; j++)
                {
                    var index = i * _rows + j;
                    Point3d a = new(u[i], v[j], 0), b = new(u[i + 1], v[j], 0);
                    Point3d c = new(u[i + 1], v[j + 1], 0), d = new(u[i], v[j + 1], 0);
                    loops[index] = new BrepLoop(
                    [
                        Trim(horizontal[i * v.Length + j], a, b, false),
                        Trim(vertical[(i + 1) * _rows + j], b, c, false),
                        Trim(horizontal[i * v.Length + j + 1], d, c, true),
                        Trim(vertical[i * _rows + j], a, d, true),
                    ]);
                    faces[index] = new(patches[index], [new(index)]);
                    uses[index] = new(new(index), false);
                    uses[patches.Length + index] = new(new(index), true);
                }
            return new(_vertices.ToArray(), _edges.ToArray(), loops, faces, [new(new(0), uses)], [new(true, [new(0)])], tolerance);
        }

        private BSplineSurface[] SplitPatches()
        {
            var patches = new BSplineSurface[_columns * _rows];
            var rest = source;
            for (var i = 0; i < _columns; i++)
            {
                var column = rest;
                if (i + 1 < _columns)
                    (column, rest) = rest.SplitU(u[i + 1]);
                for (var j = 0; j < _rows; j++)
                {
                    var patch = column;
                    if (j + 1 < _rows)
                        (patch, column) = column.SplitV(v[j + 1]);
                    patches[i * _rows + j] = patch;
                }
            }
            return patches;
        }

        private double? ReadSeam(bool alongU)
        {
            var fixedParameters = alongU ? u : v;
            var varying = alongU ? v : u;
            var (a, b) = (fixedParameters[0], fixedParameters[^1]);
            var first = alongU ? source.CreateIsoCurveAtU(a) : source.CreateIsoCurveAtV(a);
            var last = alongU ? source.CreateIsoCurveAtU(b) : source.CreateIsoCurveAtV(b);
            if (first.ControlPoints.SequenceEqual(last.ControlPoints) && first.Weights.SequenceEqual(last.Weights))
                return 0;
            if (!source.IsClosed(alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V, distanceTolerance: tolerance))
                return null;
            Point3d start = alongU ? new(b, varying[0], 0) : new(varying[0], b, 0);
            Point3d end = alongU ? new(b, varying[^1], 0) : new(varying[^1], b, 0);
            var trim = new LineSegment3d(start, end).ToBSplineCurve().Reparameterize(new(first.DomainStart, first.DomainEnd));
            return first.TryBoundLiftGap(trim, source, out var gap, resolution: tolerance, sufficientBound: tolerance) && gap <= tolerance
                ? gap : null;
        }

        private GridEdge ReadEdge(BSplineCurve curve, int start, int end)
        {
            var first = curve.Evaluate(curve.DomainStart);
            var radius = 0d;
            foreach (var p in curve.ControlPoints)
                radius = Math.Max(radius, p.OffsetFrom(first).Length);
            var collapsed = radius <= tolerance;
            if (collapsed)
                Weld(start, end);
            return new(curve, start, end, collapsed);
        }

        private BrepVertexId[] MakeVertices()
        {
            var ids = new BrepVertexId[_parents.Length];
            for (var i = 0; i < u.Length; i++)
                for (var j = 0; j < v.Length; j++)
                {
                    var index = Corner(i, j);
                    var point = source.Evaluate(u[i], v[j]);
                    var root = Find(index);
                    if (root == index)
                    {
                        ids[index] = new(_vertices.Count);
                        _vertices.Add(new(point));
                    }
                    else
                    {
                        var id = ids[index] = ids[root];
                        IncludeVertexGap(id, point);
                    }
                }
            return ids;
        }

        private GridEdge AddEdge(GridEdge item, BrepVertexId[] ids, double seamGap)
        {
            var curve = item.Curve;
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            var (start, end) = (ids[item.Start], ids[item.End]);
            IncludeVertexGap(start, curve.Evaluate(range.Min));
            IncludeVertexGap(end, curve.Evaluate(range.Max));
            if (item.Collapsed)
            {
                foreach (var point in curve.ControlPoints)
                    IncludeVertexGap(start, point);
                return item with { Pole = start };
            }
            var edge = new BrepEdgeId(_edges.Count);
            _edges.Add(new(curve, range, start, end) { Tolerance = seamGap });
            return item with { Edge = edge };
        }

        private BrepTrim Trim(GridEdge item, Point3d start, Point3d end, bool reverse)
        {
            var line = new LineSegment3d(start, end).ToBSplineCurve();
            var uv = item.Edge is { } edge ? line.Reparameterize(_edges[edge.Index].Interval) : line;
            return new(item.Edge, item.Pole, reverse, uv);
        }

        private void IncludeVertexGap(BrepVertexId id, Point3d point)
        {
            var vertex = _vertices[id.Index];
            var separation = vertex.Point.OffsetFrom(point).Length;
            if (!double.IsFinite(separation))
                throw new ArithmeticException("A grid vertex tolerance exceeds the finite range.");
            if (separation > vertex.Tolerance)
                _vertices[id.Index] = vertex with { Tolerance = separation };
        }

        private int Corner(int i, int j) => i * v.Length + j;

        private void Weld(int a, int b)
        {
            a = Find(a);
            b = Find(b);
            _parents[Math.Max(a, b)] = Math.Min(a, b);
        }

        private int Find(int index)
        {
            while (_parents[index] != index)
            {
                _parents[index] = _parents[_parents[index]];
                index = _parents[index];
            }
            return index;
        }

        private readonly record struct GridEdge(BSplineCurve Curve, int Start, int End, bool Collapsed, BrepEdgeId? Edge = null,
            BrepVertexId? Pole = null);
    }
}
