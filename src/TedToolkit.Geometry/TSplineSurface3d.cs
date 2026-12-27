// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-nurbs/src/tspline/{mod,cage}.rs and doc/src/tspline_surface.rs.

namespace TedToolkit.Geometry;

/// <summary>A rational spline on a rectangular index mesh that admits T-junctions.</summary>
/// <remarks>Each crossing of a row and a column carries one control, ordered by row then column.
/// Controls have their own local knot vectors. A degree-p direction reserves (p−1)/2 lines
/// outside each end of its active interval. These hidden controls belong to the net.</remarks>
public sealed partial class TSplineSurface3d : ISurface3d
{
    private const double MinimumNormalWeight = 2.2250738585072014e-308;
    private readonly Mesh _mesh;
    private readonly HomogeneousPoint3d[] _controls;
    private readonly Point3d[] _points;
    private readonly double[] _weights;
    private readonly ushort[] _localU;
    private readonly ushort[] _localV;

    /// <summary>Constructs a T-spline from index lines, runs of grid edges and weighted vertices.</summary>
    /// <param name="degreeU">Odd degree along the rows, from 1 through 15.</param>
    /// <param name="degreeV">Odd degree along the columns, from 1 through 15.</param>
    /// <param name="knotsU">Finite nondecreasing column values, including the frame.</param>
    /// <param name="knotsV">Finite nondecreasing row values, including the frame.</param>
    /// <param name="runs">Closed outer rectangle and interior runs. Overlaps are taken once.</param>
    /// <param name="controlPoints">One Cartesian point per vertex, U index varying fastest.</param>
    /// <param name="weights">One finite positive weight per control, including unit weights.</param>
    /// <exception cref="ArgumentException">The index mesh, domain, control counts, values or supports are invalid.</exception>
    /// <exception cref="NotSupportedException">The degrees or mesh exceed the kernel limits.</exception>
    public TSplineSurface3d(int degreeU, int degreeV, ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV,
        ReadOnlySpan<TSplineRun> runs, ReadOnlySpan<Point3d> controlPoints, ReadOnlySpan<double> weights)
        : this(degreeU, degreeV, new Mesh(knotsU, knotsV, runs), controlPoints, weights)
    {
    }

    /// <summary>Creates a rational T-spline directly from its homogeneous controls.</summary>
    /// <param name="degreeU">Odd degree along each row, from 1 through 15.</param>
    /// <param name="degreeV">Odd degree along each column, from 1 through 15.</param>
    /// <param name="knotsU">Nondecreasing finite column values, including the frame.</param>
    /// <param name="knotsV">Nondecreasing finite row values, including the frame.</param>
    /// <param name="runs">Closed outer rectangle and interior edge runs.</param>
    /// <param name="controls">One weighted numerator and weight per vertex in row order, U varying fastest.</param>
    /// <returns>A surface retaining the supplied homogeneous coordinates in its own storage.</returns>
    /// <exception cref="ArgumentException">The mesh or support is invalid, the counts disagree, or a control
    /// lacks a finite projection or a weight greater than the smallest positive normal double.</exception>
    /// <exception cref="NotSupportedException">The degrees or mesh exceed the kernel limits.</exception>
    public static TSplineSurface3d FromHomogeneous(int degreeU, int degreeV, ReadOnlySpan<double> knotsU,
        ReadOnlySpan<double> knotsV, ReadOnlySpan<TSplineRun> runs, ReadOnlySpan<HomogeneousPoint3d> controls) =>
        FromHomogeneous(degreeU, degreeV, new Mesh(knotsU, knotsV, runs), controls);

    private TSplineSurface3d(int degreeU, int degreeV, Mesh mesh,
        ReadOnlySpan<Point3d> controlPoints, ReadOnlySpan<double> weights)
        : this(degreeU, degreeV, mesh, WeightControlNet(mesh, controlPoints, weights))
    {
        // Definition::local_spline validates the weighted net but retains the
        // supplied Cartesian points for picks and moves. Even one division
        // after weighting can change the winner of a nearest-control tie.
        controlPoints.CopyTo(_points);
    }

    private TSplineSurface3d(int degreeU, int degreeV, Mesh mesh, HomogeneousPoint3d[] controls)
    {
        RequireOddDegree(degreeU);
        RequireOddDegree(degreeV);
        _mesh = mesh;
        DegreeU = degreeU;
        DegreeV = degreeV;
        var hu = degreeU / 2;
        var hv = degreeV / 2;
        mesh.RequireFrame(hu, hv);
        ActiveSurfaceBounds = new(mesh.U[hu], mesh.V[hv], mesh.U[^(hu + 1)], mesh.V[^(hv + 1)]);
        if (controls.Length != mesh.Anchors.Length)
            throw new ArgumentException("Each T-mesh vertex needs one control point.", nameof(controls));

        _controls = controls;
        _points = new Point3d[controls.Length];
        _weights = new double[controls.Length];
        _localU = new ushort[controls.Length * (degreeU + 2)];
        _localV = new ushort[controls.Length * (degreeV + 2)];
        for (var k = 0; k < controls.Length; k++)
        {
            if (!(controls[k].Weight > MinimumNormalWeight) || !controls[k].TryGetCartesianPoint(out _points[k]))
                throw new ArgumentException("Each homogeneous control must have a finite projection and positive usable weight.");
            _weights[k] = controls[k].Weight;
            mesh.Trace(mesh.Anchors[k], true, LocalU(k));
            mesh.Trace(mesh.Anchors[k], false, LocalV(k));
        }
    }

    // Definition::placed_spline and cage.rs::Edges::of operate on the
    // kernel's projected controls. Construction checked every projection.
    private Point3d ProjectedControl(int vertex)
    {
        if (!_controls[vertex].TryGetCartesianPoint(out var point))
            throw new ArithmeticException("The weighted T-spline control has no finite projection.");
        return point;
    }

    private static HomogeneousPoint3d[] WeightControlNet(Mesh mesh, ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights)
    {
        if (points.Length != weights.Length || points.Length != mesh.Anchors.Length)
            throw new ArgumentException("Each T-mesh vertex needs one point and one weight.");
        var result = new HomogeneousPoint3d[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            if (!points[i].IsFinite || !(weights[i] > 0 && double.IsFinite(weights[i])))
                throw new ArgumentException("Each point must be finite and its weight finite and positive.");
            result[i] = new(points[i].OffsetFrom(default).Scale(weights[i]), weights[i]);
        }
        return result;
    }

    private static void RequireOddDegree(int degree)
    {
        if (degree is < 1 or > 16 || degree % 2 == 0)
            throw new NotSupportedException("A vertex-anchored T-spline requires odd degrees between one and fifteen.");
    }

    /// <summary>Gets the blending degree along the rows.</summary>
    public int DegreeU { get; }

    /// <summary>Gets the blending degree along the columns.</summary>
    public int DegreeV { get; }

    /// <summary>Gets the U values of the column lines, including the hidden frame.</summary>
    public ReadOnlySpan<double> KnotsU => _mesh.U;

    /// <summary>Gets the V values of the row lines, including the hidden frame.</summary>
    public ReadOnlySpan<double> KnotsV => _mesh.V;

    /// <summary>Gets the Cartesian controls in mesh order, with U varying fastest.</summary>
    /// <remarks>Cartesian input and control moves retain the supplied positions. A homogeneous
    /// net or a kernel refinement reports its projected positions. Rounding can make these differ
    /// even with the same <see cref="WeightedControls"/>.</remarks>
    public ReadOnlySpan<Point3d> ControlPoints => _points;

    /// <summary>Gets the positive weights in the same order as the controls.</summary>
    public ReadOnlySpan<double> Weights => _weights;

    /// <summary>Gets the original weighted numerators and weights, with the U index varying fastest.</summary>
    public ReadOnlySpan<HomogeneousPoint3d> WeightedControls => _controls;

    /// <summary>Gets the maximal edge runs, columns first and then rows, each in increasing line order.</summary>
    public ReadOnlySpan<TSplineRun> Runs => _mesh.Runs;

    /// <summary>Gets the rectangle between the innermost frame boundaries.</summary>
    public Bounds2d ActiveSurfaceBounds { get; }

    /// <summary>Gets whether every grid line is complete, with no T-junctions.</summary>
    public bool IsRegular => _mesh.Regular;

    /// <summary>Builds an evenly parameterized rectangle in the XY plane from the origin.</summary>
    /// <param name="width">Finite X extent in (0, 100000].</param>
    /// <param name="height">Finite Y extent in (0, 100000].</param>
    /// <param name="spansU">One through 64 visible columns of cells.</param>
    /// <param name="spansV">One through 64 visible rows of cells.</param>
    /// <param name="degree">The authored degree in both directions, one or three.</param>
    /// <returns>A unit-weight cage with one unit of parameter per visible span.</returns>
    /// <exception cref="ArgumentOutOfRangeException">A dimension, span count or degree is outside the creation limits.</exception>
    /// <exception cref="NotSupportedException">A frame control exceeds 100,000 units on either axis.</exception>
    public static TSplineSurface3d CreateFlat(double width, double height, int spansU, int spansV, int degree = 3)
    {
        if (width is not (> 0 and <= 100_000))
            throw new ArgumentOutOfRangeException(nameof(width));
        if (height is not (> 0 and <= 100_000))
            throw new ArgumentOutOfRangeException(nameof(height));
        if (spansU is < 1 or > 64)
            throw new ArgumentOutOfRangeException(nameof(spansU));
        if (spansV is < 1 or > 64)
            throw new ArgumentOutOfRangeException(nameof(spansV));
        if (degree is not (1 or 3))
            throw new ArgumentOutOfRangeException(nameof(degree));

        var result = CreateFlatGrid(width, height, spansU, spansV, degree);
        // The saved definition checks every coordinate after initial construction.
        // The exterior Greville points can reach beyond a valid visible size.
        result.RequireEditableCage();
        return result;
    }

    /// <summary>Builds the kernel's full rectangular Greville grid in the XY plane.</summary>
    /// <param name="width">Finite positive X extent.</param>
    /// <param name="height">Finite positive Y extent.</param>
    /// <param name="spansU">Positive number of visible cells along U.</param>
    /// <param name="spansV">Positive number of visible cells along V.</param>
    /// <param name="degree">Odd degree from 1 through 15 for both directions.</param>
    /// <returns>A unit-weight surface starting at the origin, with one parameter unit per span.</returns>
    /// <remarks>The grid includes the hidden frame. Use <see cref="CreateFlat"/> for a cage within
    /// the initial editing limits.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An extent is nonfinite or nonpositive, or a span count is nonpositive.</exception>
    /// <exception cref="NotSupportedException">The degree is unsupported or the frame-inclusive grid exceeds the kernel budget.</exception>
    /// <exception cref="ArgumentException">A computed control is not finite.</exception>
    public static TSplineSurface3d CreateFlatGrid(double width, double height, int spansU, int spansV, int degree = 3)
    {
        if (!(width > 0 && double.IsFinite(width)))
            throw new ArgumentOutOfRangeException(nameof(width));
        if (!(height > 0 && double.IsFinite(height)))
            throw new ArgumentOutOfRangeException(nameof(height));
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(spansU);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(spansV);
        RequireOddDegree(degree);
        if (spansU > MaxIndexLines - degree || spansV > MaxIndexLines - degree)
            throw new NotSupportedException("The frame exceeds the kernel line limit.");
        CheckGridSize(spansU + degree, spansV + degree);

        var frame = degree / 2;
        var u = Enumerable.Range(-frame, spansU + degree).Select(i => (double)i).ToArray();
        var v = Enumerable.Range(-frame, spansV + degree).Select(i => (double)i).ToArray();
        var mesh = Mesh.Tensor(u, v);
        var points = new Point3d[mesh.Anchors.Length];
        var weights = new double[points.Length];
        for (var k = 0; k < points.Length; k++)
        {
            var i = k % u.Length;
            var j = k / u.Length;
            points[k] = new(width * Greville(u, i) / spansU, height * Greville(v, j) / spansV, 0);
            weights[k] = 1;
        }
        return new TSplineSurface3d(degree, degree, mesh, points, weights);

        // Rays reaching the frame repeat the last line. The inner p values
        // of a local vector on the full mesh therefore straddle its anchor.
        double Greville(double[] grid, int anchor)
        {
            var sum = 0d;
            for (var j = -frame; j <= frame; j++)
                sum += grid[Math.Clamp(anchor + j, 0, grid.Length - 1)];
            return sum / degree;
        }
    }

    internal static TSplineSurface3d CreateTensorGrid(int degreeU, int degreeV, ReadOnlySpan<double> knotsU,
        ReadOnlySpan<double> knotsV, ReadOnlySpan<Point3d> controlPoints, ReadOnlySpan<double> weights) =>
        new(degreeU, degreeV, Mesh.Tensor(knotsU, knotsV), controlPoints, weights);

    internal static TSplineSurface3d CreateHomogeneousGrid(int degreeU, int degreeV, ReadOnlySpan<double> knotsU,
        ReadOnlySpan<double> knotsV, ReadOnlySpan<HomogeneousPoint3d> controls) =>
        FromHomogeneous(degreeU, degreeV, Mesh.Tensor(knotsU, knotsV), controls);

    private static TSplineSurface3d FromHomogeneous(int degreeU, int degreeV, Mesh mesh, ReadOnlySpan<HomogeneousPoint3d> controls)
    {
        if (mesh.Anchors.Length != controls.Length)
            throw new ArgumentException("The mesh does not match the homogeneous controls.", nameof(controls));
        return new(degreeU, degreeV, mesh, controls.ToArray());
    }

    /// <summary>Reads both local support knot vectors of a control, including the repeated ray ends.</summary>
    /// <param name="vertex">The zero-based control index, including frame vertices.</param>
    /// <returns>Copies of the U and V support knots.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The vertex does not belong to this surface.</exception>
    public (double[] U, double[] V) GetLocalKnots(int vertex)
    {
        CheckVertex(vertex);
        var u = new double[DegreeU + 2];
        var v = new double[DegreeV + 2];
        CopyKnots(LocalU(vertex), _mesh.U, u);
        CopyKnots(LocalV(vertex), _mesh.V, v);
        return (u, v);
    }

    /// <summary>Reads both local knot vectors as grid indices.</summary>
    /// <param name="vertex">Zero-based control index, including the hidden frame.</param>
    /// <returns>Independent index arrays into <see cref="KnotsU"/> and <see cref="KnotsV"/>.
    /// Rays repeat their last index at the boundary and skip lines that stop short.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The index does not identify a control.</exception>
    public (int[] U, int[] V) GetLocalKnotIndices(int vertex)
    {
        CheckVertex(vertex);
        var u = new int[DegreeU + 2];
        var v = new int[DegreeV + 2];
        for (var i = 0; i < u.Length; i++)
            u[i] = LocalU(vertex)[i];
        for (var i = 0; i < v.Length; i++)
            v[i] = LocalV(vertex)[i];
        return (u, v);
    }

    private void CheckVertex(int vertex)
    {
        if (vertex < 0 || vertex >= _points.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
    }

    private Span<ushort> LocalU(int vertex) => _localU.AsSpan(vertex * (DegreeU + 2), DegreeU + 2);
    private Span<ushort> LocalV(int vertex) => _localV.AsSpan(vertex * (DegreeV + 2), DegreeV + 2);

    private static void CopyKnots(ReadOnlySpan<ushort> indices, double[] grid, Span<double> output)
    {
        for (var i = 0; i < indices.Length; i++)
            output[i] = grid[indices[i]];
    }

    /// <inheritdoc/>
    public Point3d Evaluate(double u, double v) => Sample(u, v, false).Point;

    /// <inheritdoc/>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        Sample(u, v, true);

    private (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) Sample(double u, double v, bool derivatives)
    {
        if (!ActiveSurfaceBounds.U.Contains(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!ActiveSurfaceBounds.V.Contains(v))
            throw new ArgumentOutOfRangeException(nameof(v));

        var end = ActiveSurfaceBounds.Max;
        var point = default(HomogeneousPoint3d);
        var du = default(HomogeneousPoint3d);
        var dv = default(HomogeneousPoint3d);
        Span<double> ku = stackalloc double[DegreeU + 2];
        Span<double> kv = stackalloc double[DegreeV + 2];
        Span<double> a = stackalloc double[derivatives ? 2 : 1];
        Span<double> b = stackalloc double[derivatives ? 2 : 1];
        for (var k = 0; k < _controls.Length; k++)
        {
            var s = LocalU(k);
            var t = LocalV(k);
            if (u < _mesh.U[s[0]] || u > _mesh.U[s[^1]] || v < _mesh.V[t[0]] || v > _mesh.V[t[^1]])
                continue;
            CopyKnots(s, _mesh.U, ku);
            CopyKnots(t, _mesh.V, kv);
            SplineKnots.EvaluateLocalBasisDerivatives(ku, u, a, u == end.X ? SplineKnotSide.Left : SplineKnotSide.Right);
            SplineKnots.EvaluateLocalBasisDerivatives(kv, v, b, v == end.Y ? SplineKnotSide.Left : SplineKnotSide.Right);
            var h = _controls[k];
            Accumulate(ref point, h, a[0] * b[0]);
            if (derivatives)
            {
                Accumulate(ref du, h, a[1] * b[0]);
                Accumulate(ref dv, h, a[0] * b[1]);
            }
        }
        if (!(point.Weight > MinimumNormalWeight) || !point.TryGetCartesianPoint(out var position))
            throw new ArithmeticException("The T-spline basis has no finite projection here.");
        if (!derivatives)
            return (position, default, default);
        var p = position.OffsetFrom(default);
        var first = du.Numerator.Subtract(p.Scale(du.Weight)).Divide(point.Weight);
        var second = dv.Numerator.Subtract(p.Scale(dv.Weight)).Divide(point.Weight);
        if (!first.IsFinite || !second.IsFinite)
            throw new ArithmeticException("The T-spline first partials exceed the finite range.");
        return (position, first, second);

        static void Accumulate(ref HomogeneousPoint3d sum, HomogeneousPoint3d control, double basis)
        {
            if (basis != 0)
                sum = new(sum.Numerator.Add(control.Numerator.Scale(basis)), sum.Weight + control.Weight * basis);
        }
    }
}
