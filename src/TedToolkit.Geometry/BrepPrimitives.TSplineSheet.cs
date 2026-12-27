// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/tspline.rs::patch_faces.

// Adapts doc/src/{tspline_surface.rs::Definition::sheet,forms/placement.rs::from_matrix}.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Builds the feature's one-face T-spline sheet in the supplied model frame.</summary>
    /// <param name="localCage">The editable cage in its own coordinates, including its hidden frame.</param>
    /// <param name="placement">A proper rigid map from the cage into model space, with the local corner as its origin.</param>
    /// <param name="tolerance">A finite nonnegative model tolerance or null to use the placed sheet's corner size.</param>
    /// <param name="cancellationToken">Cancels before placement and between construction stages.</param>
    /// <returns>The placed sheet with the original chart. If a single tensor is unavailable, the local elements share edges.</returns>
    /// <remarks>The placement is applied to the controls once, before completing local grid lines.
    /// Supply the final corner frame, accounting for any centering or occurrence transform in the caller.</remarks>
    /// <exception cref="ArgumentNullException">The local cage is null.</exception>
    /// <exception cref="ArgumentException">The frame is invalid or a placed control cannot be represented.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The supplied tolerance is negative or nonfinite.</exception>
    /// <exception cref="NotSupportedException">The cage exceeds the editing limits or the sheet cannot be assembled.</exception>
    /// <exception cref="ArithmeticException">A calculation exceeds the finite range.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static Brep CreatePlacedTSplineSheet(TSplineSurface3d localCage, Transform3d placement,
        double? tolerance = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(localCage);
        cancellationToken.ThrowIfCancellationRequested();
        var placed = localCage.PlaceCage(placement);
        return CreateTSplineSheet(placed, oneFace: true, tolerance, cancellationToken);
    }

    // This route also handles a refused one-tensor completion. All incidence
    // keys are authored knot values. A geometric near miss at unrelated
    // parameters must never weld two vertices or merge two edges.
    internal static Brep CreateLocalTSplineSheet(TSplineSurface3d cage, double? tolerance, CancellationToken cancellationToken)
    {
        var patches = cage.ExtractLocalPatches(cancellationToken);
        if (patches.Count == 0)
            throw new NotSupportedException("The cage has no positive-area patches.");

        var columns = new Dictionary<double, SortedSet<double>>();
        var rows = new Dictionary<double, SortedSet<double>>();
        foreach (var patch in patches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var box = patch.Chart;
            Register(columns, box.Min.X, box.V);
            Register(columns, box.Max.X, box.V);
            Register(rows, box.Min.Y, box.U);
            Register(rows, box.Max.Y, box.U);
        }

        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new BrepLoop[patches.Count];
        var faces = new BrepFace[patches.Count];
        var uses = new BrepFaceUse[2 * patches.Count];
        var ids = new Dictionary<Point2d, BrepVertexId>();
        var pieces = new Dictionary<(Point2d Start, Point2d End), BrepEdgeId>();
        var sides = new List<(BrepEdgeId Edge, BrepTrim Trim, int Face)>();
        var bounds = Bounds3d.Empty;
        for (var index = 0; index < patches.Count; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (chart, surface) = patches[index];
            var trims = new List<BrepTrim>();
            for (var side = 0; side < 4; side++)
            {
                var alongU = side % 2 == 0;
                var extent = alongU ? chart.U : chart.V;
                var station = side switch { 0 => chart.Min.Y, 1 => chart.Max.X, 2 => chart.Max.Y, _ => chart.Min.X };
                var line = (alongU ? rows : columns)[station];
                var boundary = alongU ? surface.CreateIsoCurveAtV(side == 0 ? 0 : 1) :
                    surface.CreateIsoCurveAtU(side == 3 ? 0 : 1);
                var knots = line.GetViewBetween(extent.Min, extent.Max).ToArray();
                var reverse = side >= 2;
                for (var i = 1; i < knots.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var k = reverse ? knots.Length - i : i;
                    var first = knots[k - 1];
                    var last = knots[k];
                    var a = alongU ? new Point2d(first, station) : new Point2d(station, first);
                    var b = alongU ? new Point2d(last, station) : new Point2d(station, last);
                    var low = (first - extent.Min) / extent.Length;
                    var high = (last - extent.Min) / extent.Length;
                    if (!(0 <= low && low < high && high <= 1))
                        throw new NotSupportedException("A T-junction cannot be resolved in its patch chart.");
                    var uv0 = alongU ? new Point3d(low, side == 0 ? 0 : 1, 0) : new Point3d(side == 3 ? 0 : 1, low, 0);
                    var uv1 = alongU ? uv0 with { X = high } : uv0 with { Y = high };
                    if (!pieces.TryGetValue((a, b), out var id))
                    {
                        id = new(edges.Count);
                        var spline = boundary.Extract(new(low, high)).Reparameterize(new(0, 1));
                        var start = Vertex(a, spline.ControlPoints[0]);
                        var end = Vertex(b, spline.ControlPoints[^1]);
                        edges.Add(new(spline, new(0, 1), start, end));
                        pieces.Add((a, b), id);
                    }
                    var range = edges[id.Index].Interval;
                    var trim = new BSplineCurve(1, [uv0, uv1], [range.Min, range.Min, range.Max, range.Max]);
                    var use = new BrepTrim(id, null, reverse, trim);
                    trims.Add(use);
                    sides.Add((id, use, index));
                }
            }
            loops[index] = new(trims.ToArray());
            faces[index] = new(surface, [new(index)]);
            uses[index] = new(new(index), false);
            uses[index + faces.Length] = new(new(index), true);
        }

        var limit = tolerance ?? Math.Max(1e-5, bounds.Size.Length * 1e-6);
        if (!double.IsFinite(limit) || limit < 0)
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        for (var i = 0; i < vertices.Count; i++)
            vertices[i] = vertices[i] with { Tolerance = limit };
        for (var i = 0; i < edges.Count; i++)
        {
            var edge = edges[i];
            var curve = (BSplineCurve)edge.Curve;
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                !(curve.ControlPoints[0].OffsetFrom(vertices[start.Index].Point).Length <= limit) ||
                !(curve.ControlPoints[^1].OffsetFrom(vertices[end.Index].Point).Length <= limit))
                throw new NotSupportedException("A patch endpoint misses its shared corner.");
            edges[i] = edge with { Tolerance = limit };
        }

        // Prove the lift on the entire restricted side, including the long
        // neighbour of a T-junction. Equal chart keys alone do not establish
        // spatial continuity at a knot of full multiplicity.
        foreach (var (id, trim, face) in sides)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var curve = edges[id.Index];
            var surface = patches[face].Surface;
            if (!curve.Curve.TryBoundLiftGap(trim.ParameterCurve, surface, out var gap, curve.Interval,
                    resolution: limit, sufficientBound: limit, cancellationToken: cancellationToken) || !(gap <= limit))
                throw new NotSupportedException("A T-spline side does not have a certified common spatial edge.");
        }

        var sheet = new Brep(vertices.ToArray(), edges.ToArray(), loops, faces,
            [new(new(0), uses)], [new(true, [new(0)])], limit);
        if (sheet.CheckTopology(cancellationToken).Length != 0)
            throw new NotSupportedException("The patch boundaries do not form one valid T-spline sheet.");
        return sheet;

        BrepVertexId Vertex(Point2d key, Point3d point)
        {
            if (!ids.TryGetValue(key, out var vertex))
            {
                vertex = new(vertices.Count);
                ids.Add(key, vertex);
                vertices.Add(new(point));
                bounds = bounds.Include(point);
            }
            return vertex;
        }

        static void Register(Dictionary<double, SortedSet<double>> stations, double line, ParameterInterval extent)
        {
            if (!stations.TryGetValue(line, out var cuts))
                stations.Add(line, cuts = []);
            cuts.Add(extent.Min);
            cuts.Add(extent.Max);
        }
    }
}

public sealed partial class TSplineSurface3d
{
    /// <summary>Places a local editable cage in model space, including every hidden control.</summary>
    /// <param name="placement">A finite, right-handed rigid frame whose origin lies within
    /// 100,000 units of zero on each axis. The translation is the image of local zero.</param>
    /// <returns>A new cage with the same knots, runs and weights. Model coordinates can exceed
    /// the limits for local editing.</returns>
    /// <remarks>Place the checked Cartesian controls and then reapply their weights, matching
    /// the feature replay order even for rational cages. Keep the original for subsequent edits.</remarks>
    /// <exception cref="ArgumentException">The frame is invalid or a weighted control loses its finite projection.</exception>
    /// <exception cref="NotSupportedException">The local cage exceeds the authored degree, grid or coordinate limits.</exception>
    public TSplineSurface3d PlaceCage(Transform3d placement)
    {
        RequireFeaturePlacement(placement);
        RequireEditableCage();
        var points = new Point3d[_points.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = placement.Transform(ProjectedControl(i));
        return new(DegreeU, DegreeV, _mesh, WeightControlNet(_mesh, points, _weights));
    }

    internal static void RequireFeaturePlacement(Transform3d placement)
    {
        // doc/src/forms/placement.rs::from_matrix and cad-geom/src/frame.rs::proper_axes.
        // Keep the supplied directions, including accepted rounding in each axis.
        const double slack = 1e-8;
        Span<double> matrix = stackalloc double[16];
        placement.CopyRowVectorMatrixTo(matrix);
        var x = placement.XAxis;
        var y = placement.YAxis;
        var z = placement.ZAxis;
        if (!(Math.Abs(matrix[3]) <= 1e-10 && Math.Abs(matrix[7]) <= 1e-10 &&
            Math.Abs(matrix[11]) <= 1e-10 && Math.Abs(matrix[15] - 1) <= 1e-10 &&
            placement.Origin.MaximumMagnitude <= 100_000 &&
            Math.Abs(x.LengthSquared - 1) <= slack && Math.Abs(y.LengthSquared - 1) <= slack &&
            Math.Abs(z.LengthSquared - 1) <= slack && Math.Abs(x.Dot(y)) <= slack &&
            Math.Abs(y.Dot(z)) <= slack && Math.Abs(z.Dot(x)) <= slack && x.Cross(y).Dot(z) >= 1 - slack))
            throw new ArgumentException("Use a proper rigid placement with a bounded origin.", nameof(placement));
    }
}
