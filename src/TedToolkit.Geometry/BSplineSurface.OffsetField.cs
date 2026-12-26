// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts nurbs/offset_field.rs and solidcore-ops/src/surface_cvs/field.rs::offset_field.

namespace TedToolkit.Geometry;

/// <summary>Moves a control point by a vector in model units.</summary>
/// <param name="Index">The point's zero-based U and V indices.</param>
/// <param name="Offset">The Cartesian displacement of the control point.</param>
public readonly record struct SurfaceControlPointOffset(SurfaceControlPointIndex Index, Vector3d Offset);

/// <summary>The control rows held along one side of a surface offset field.</summary>
public enum SurfaceOffsetLock
{
    /// <summary>Allow every row to move.</summary>
    Free,
    /// <summary>Hold the boundary row.</summary>
    G0,
    /// <summary>Hold the boundary and its first adjacent row.</summary>
    G1,
    /// <summary>Hold the boundary and its two adjacent rows.</summary>
    G2,
}

/// <summary>Control rows to hold when making an offset field.</summary>
/// <param name="MinimumU">Lock at the first U row.</param>
/// <param name="MaximumU">Lock at the last U row.</param>
/// <param name="MinimumV">Lock at the first V column.</param>
/// <param name="MaximumV">Lock at the last V column.</param>
/// <remarks>On clamped axes, holding one, two or three rows fixes the boundary curve and its
/// cross derivatives through order zero, one or two respectively. The default leaves every side free.</remarks>
public readonly record struct SurfaceOffsetLocks(SurfaceOffsetLock MinimumU = SurfaceOffsetLock.Free,
    SurfaceOffsetLock MaximumU = SurfaceOffsetLock.Free, SurfaceOffsetLock MinimumV = SurfaceOffsetLock.Free,
    SurfaceOffsetLock MaximumV = SurfaceOffsetLock.Free)
{
    /// <summary>Holds all four sides to the same order.</summary>
    public static SurfaceOffsetLocks All(SurfaceOffsetLock level) => new(level, level, level, level);

    internal bool Holds(SurfaceControlPointIndex point, int rows, int columns) =>
        point.U < (int)MinimumU || rows - point.U <= (int)MaximumU ||
        point.V < (int)MinimumV || columns - point.V <= (int)MaximumV;
}

/// <summary>A reusable tensor-product field of control point displacements in normalized parameters.</summary>
/// <remarks>The layout is independent of the support's original parameter units. It can be saved and
/// restored using the degrees, full knot arrays and Cartesian vectors, with V varying fastest.</remarks>
public sealed class SplineOffsetField
{
    private const double KnotTolerance = 1e-12;
    private const int MaximumElevatedDegree = 17;
    private readonly double[] _knotsU;
    private readonly double[] _knotsV;
    private readonly Vector3d[] _vectors;

    /// <summary>Restores a field from its degrees, normalized knot vectors and displacement grid.</summary>
    /// <param name="degreeU">Positive U degree.</param>
    /// <param name="degreeV">Positive V degree.</param>
    /// <param name="knotsU">Expanded U knots with extreme values zero and one.</param>
    /// <param name="knotsV">Expanded V knots with extreme values zero and one.</param>
    /// <param name="vectors">Finite displacements in model units, with V varying fastest.</param>
    /// <exception cref="ArgumentException">The degrees, knots or grid do not form a finite spline field.</exception>
    public SplineOffsetField(int degreeU, int degreeV, ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV,
        ReadOnlySpan<Vector3d> vectors)
    {
        Validate(knotsU, degreeU, nameof(knotsU));
        Validate(knotsV, degreeV, nameof(knotsV));
        if ((long)(knotsU.Length - degreeU - 1) * (knotsV.Length - degreeV - 1) != vectors.Length)
            throw new ArgumentException("The vector count must match the knot grid.", nameof(vectors));
        foreach (var vector in vectors)
            if (!vector.IsFinite)
                throw new ArgumentException("Every offset must be finite.", nameof(vectors));

        DegreeU = degreeU;
        DegreeV = degreeV;
        _knotsU = knotsU.ToArray();
        _knotsV = knotsV.ToArray();
        _vectors = vectors.ToArray();

        static void Validate(ReadOnlySpan<double> knots, int degree, string name)
        {
            if (degree < 1 || knots.Length < 2L * degree + 2 || knots[0] != 0 || knots[^1] != 1)
                throw new ArgumentException("Each axis needs a positive degree and expanded knots from zero to one.", name);
            SplineBasis.ValidateKnots(knots, degree, knots.Length - degree - 1, name, requireClamped: false, allowBreaks: true);
        }
    }

    /// <summary>Gets the polynomial degree in U.</summary>
    public int DegreeU { get; }

    /// <summary>Gets the polynomial degree in V.</summary>
    public int DegreeV { get; }

    /// <summary>Gets the full U knot vector normalized to [0, 1].</summary>
    public ReadOnlySpan<double> KnotsU => _knotsU;

    /// <summary>Gets the full V knot vector normalized to [0, 1].</summary>
    public ReadOnlySpan<double> KnotsV => _knotsV;

    /// <summary>Gets the displacements in U-major order with V varying fastest.</summary>
    public ReadOnlySpan<Vector3d> Vectors => _vectors;

    /// <summary>Gets whether every displacement vanishes exactly.</summary>
    public bool IsZero => _vectors.All(static vector => vector == default);

    /// <summary>Checks degrees, dimensions and complete normalized knots against another surface.</summary>
    /// <param name="surface">The target surface. The point positions and weights may differ.</param>
    /// <returns>True for equal degrees and counts with normalized knots within 1e-12 in both axes.</returns>
    public bool IsOnNet(BSplineSurface surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return DegreeU == surface.DegreeU && DegreeV == surface.DegreeV &&
            SameKnots(_knotsU, Normalize(surface.KnotsU), KnotTolerance) &&
            SameKnots(_knotsV, Normalize(surface.KnotsV), KnotTolerance);
    }

    /// <summary>Applies the displacements to a spline surface in its own parameter rectangle.</summary>
    /// <param name="surface">The current surface, possibly edited or reparameterized since the field was made.</param>
    /// <returns>A new surface with the control field applied.</returns>
    /// <remarks>On a polynomial support, the sum uses common degrees and the union of knot multiplicities,
    /// taking the target's knot values within 1e-12 times the larger of one and the knot range.
    /// The union retains full interior breaks and can fill repeated active endpoints on open axes.
    /// The first and last active parameters remain fixed. An insertion strictly
    /// beyond either one cannot merge the two knot vectors.
    /// A weighted target requires a matching net. Each Cartesian control then moves by its vector and
    /// keeps its weight. The target's storage is never changed.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentException">A weighted target has a different net or the two bases cannot be aligned.
    /// Degree elevation requires a clamped axis without breaks and a target degree up to 17.</exception>
    /// <exception cref="ArithmeticException">The common basis or its control points cannot be represented.</exception>
    public BSplineSurface Apply(BSplineSurface surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        if (!surface.Weights.IsEmpty)
        {
            if (!IsOnNet(surface))
                throw new ArgumentException("A weighted support requires the original normalized spline basis.", nameof(surface));
            var points = surface.ControlPoints.ToArray();
            for (var i = 0; i < points.Length; i++)
                points[i] = points[i].Along(_vectors[i], 1);
            return BSplineSurface.FromControlNet(DegreeU, DegreeV, points, surface.KnotsU, surface.KnotsV, surface.Weights);
        }

        var displacement = BSplineSurface.FromControlNet(DegreeU, DegreeV,
            Array.ConvertAll(_vectors, static vector => vector.AsPoint()),
            Map(_knotsU, surface.KnotsU), Map(_knotsV, surface.KnotsV));
        var degreeU = Math.Max(surface.DegreeU, DegreeU);
        var degreeV = Math.Max(surface.DegreeV, DegreeV);
        var target = Raise(surface, degreeU, degreeV);
        displacement = Raise(displacement, degreeU, degreeV);
        Merge(ref target, ref displacement, true, surface.KnotsU);
        Merge(ref target, ref displacement, false, surface.KnotsV);
        if (target.ControlPoints.Length != displacement.ControlPoints.Length)
            throw new ArgumentException("Knot refinement produced incompatible control grids.", nameof(surface));

        var moved = target.ControlPoints.ToArray();
        for (var i = 0; i < moved.Length; i++)
            moved[i] = moved[i].Along(displacement.ControlPoints[i].OffsetFrom(default), 1);
        return BSplineSurface.FromControlNet(degreeU, degreeV, moved, target.KnotsU, target.KnotsV);
    }

    // nurbs/srf_tool/p2.rs::elevate_degree validates only the axis being raised.
    // Ordinary elevation clamps an open chart, losing the exterior knots that
    // define its field. The other axis may still be periodic.
    private static BSplineSurface Raise(BSplineSurface support, int degreeU, int degreeV)
    {
        if (support.DegreeU < degreeU)
            CheckAxis(support.KnotsU, support.DegreeU, degreeU);
        if (support.DegreeV < degreeV)
            CheckAxis(support.KnotsV, support.DegreeV, degreeV);
        return support.ElevateDegreeU(degreeU).ElevateDegreeV(degreeV);

        static void CheckAxis(ReadOnlySpan<double> knots, int degree, int target)
        {
            ArgumentOutOfRangeException.ThrowIfGreaterThan(target, MaximumElevatedDegree);
            SplineBasis.ValidateKnots(knots, degree, knots.Length - degree - 1, nameof(knots));
        }
    }

    internal static double[] Normalize(ReadOnlySpan<double> knots)
    {
        var first = knots[0];
        var last = knots[^1];
        var width = last - first;
        var result = new double[knots.Length];
        for (var i = 0; i < knots.Length; i++)
            result[i] = knots[i] <= first ? 0 : knots[i] >= last ? 1 : (knots[i] - first) / width;
        return result;
    }

    private static double[] Map(ReadOnlySpan<double> knots, ReadOnlySpan<double> target)
    {
        var first = target[0];
        var last = target[^1];
        var result = new double[knots.Length];
        for (var i = 0; i < knots.Length; i++)
            result[i] = knots[i] <= 0 ? first : knots[i] >= 1 ? last : first + knots[i] * (last - first);
        return result;
    }

    private static bool SameKnots(ReadOnlySpan<double> a, ReadOnlySpan<double> b, double tolerance)
    {
        if (a.Length != b.Length)
            return false;
        for (var i = 0; i < a.Length; i++)
            if (Math.Abs(a[i] - b[i]) > tolerance)
                return false;
        return true;
    }

    private static void Merge(ref BSplineSurface target, ref BSplineSurface field, bool alongU, ReadOnlySpan<double> range)
    {
        var tolerance = KnotTolerance * Math.Max(1, range[^1] - range[0]);
        var a = alongU ? target.KnotsU : target.KnotsV;
        var b = alongU ? field.KnotsU : field.KnotsV;
        var addToTarget = Missing(a, b, tolerance);
        var addToField = Missing(b, a, tolerance);
        target = target.RefineOffsetAxis(alongU, addToTarget);
        field = field.RefineOffsetAxis(alongU, addToField);
        if (!SameKnots(alongU ? target.KnotsU : target.KnotsV, alongU ? field.KnotsU : field.KnotsV, tolerance))
            throw new ArgumentException("The offset and support knots could not be merged.");
    }

    // offset_field.rs::missing. Compare each run against its first knot, and
    // fill any deficit at the knot already owned by the receiving spline.
    private static double[] Missing(ReadOnlySpan<double> own, ReadOnlySpan<double> other, double tolerance)
    {
        var insertions = new List<double>();
        var cursor = 0;
        for (var i = 0; i < other.Length;)
        {
            var value = other[i];
            var next = EndOfRun(other, i, tolerance);
            if (Math.Abs(value - own[0]) > tolerance && Math.Abs(value - own[^1]) > tolerance)
            {
                while (cursor < own.Length && value - own[cursor] > tolerance)
                    cursor = EndOfRun(own, cursor, tolerance);
                var found = cursor < own.Length && Math.Abs(value - own[cursor]) <= tolerance;
                var have = found ? EndOfRun(own, cursor, tolerance) - cursor : 0;
                for (var count = have; count < next - i; count++)
                    insertions.Add(found ? own[cursor] : value);
            }
            i = next;
        }
        insertions.Sort();
        return insertions.ToArray();

        static int EndOfRun(ReadOnlySpan<double> knots, int start, double epsilon)
        {
            var end = start + 1;
            while (end < knots.Length && Math.Abs(knots[end] - knots[start]) <= epsilon)
                end++;
            return end;
        }
    }
}

public sealed partial class BSplineSurface
{
    /// <summary>Records control point displacements in this surface's normalized spline basis.</summary>
    /// <param name="moves">Zero-based U and V indices and finite displacements in model units.
    /// Repeated moves at one index accumulate in input order. No seam or pole ties are inferred.</param>
    /// <param name="locks">The number of rows to preserve at each side, expressed as continuity levels.</param>
    /// <returns>An immutable field that can be reapplied after upstream edits.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An index or lock is invalid.</exception>
    /// <exception cref="ArgumentException">A displacement is nonfinite or targets a held row, including a zero move.</exception>
    public SplineOffsetField CreateOffsetField(ReadOnlySpan<SurfaceControlPointOffset> moves, SurfaceOffsetLocks locks = default)
    {
        if ((uint)locks.MinimumU > 3 || (uint)locks.MaximumU > 3 || (uint)locks.MinimumV > 3 || (uint)locks.MaximumV > 3)
            throw new ArgumentOutOfRangeException(nameof(locks));
        var vectors = new Vector3d[_controlPoints.Length];
        foreach (var move in moves)
        {
            if (!move.Offset.IsFinite)
                throw new ArgumentException("Every displacement must be finite.", nameof(moves));
            var cell = RequireControlIndex(move.Index, nameof(moves));
            if (locks.Holds(move.Index, ControlPointCountU, ControlPointCountV))
                throw new ArgumentException("A selected control point belongs to a locked side.", nameof(moves));
            vectors[cell] = vectors[cell].Add(move.Offset);
        }
        return new(DegreeU, DegreeV, SplineOffsetField.Normalize(KnotsU), SplineOffsetField.Normalize(KnotsV), vectors);
    }

    /// <summary>Reports which boundary curves changed between this support and its offset result.</summary>
    /// <param name="displaced">The result of applying a field over this parameter box.</param>
    /// <returns>The sides with a coordinate change above 1e-12 times the larger of one and the absolute coordinates.</returns>
    /// <remarks>Each active span of the edited surface is tested at degree plus one stations.
    /// Parameter boxes include exterior knots. The sample locations are taken from the edited
    /// chart. A support with a shorter active domain continues its outer spans to those locations.</remarks>
    /// <exception cref="ArgumentException">The two parameter boxes differ.</exception>
    /// <exception cref="ArithmeticException">Boundary evaluation cannot produce a finite point.</exception>
    public SurfaceBoundarySides GetMovedSides(BSplineSurface displaced)
    {
        ArgumentNullException.ThrowIfNull(displaced);
        if (KnotsU[0] != displaced.KnotsU[0] || KnotsU[^1] != displaced.KnotsU[^1] ||
            KnotsV[0] != displaced.KnotsV[0] || KnotsV[^1] != displaced.KnotsV[^1])
            throw new ArgumentException("Both surfaces must have the same parameter box.", nameof(displaced));

        var moved = SurfaceBoundarySides.None;
        ReadSides(true, displaced.KnotsV, displaced.DegreeV, SurfaceBoundarySides.MinimumU, SurfaceBoundarySides.MaximumU);
        ReadSides(false, displaced.KnotsU, displaced.DegreeU, SurfaceBoundarySides.MinimumV, SurfaceBoundarySides.MaximumV);
        return moved;

        void ReadSides(bool fixedU, ReadOnlySpan<double> knots, int degree, SurfaceBoundarySides near, SurfaceBoundarySides far)
        {
            var start = fixedU ? displaced.DomainU.Start : displaced.DomainV.Start;
            var cross = fixedU ? displaced.KnotsU : displaced.KnotsV;
            var order = fixedU ? displaced.DegreeU : displaced.DegreeV;
            // The high station, like the span samples below, is computed in the
            // parameter box and may round just past its final knot.
            var last = cross.Length - order - 1;
            while (cross[last - 1] == cross[last])
                last--;
            var end = cross[last - 1] + (cross[last] - cross[last - 1]) * order / order;
            for (var i = degree; i < knots.Length - degree - 1; i++)
            {
                var a = knots[i];
                var width = knots[i + 1] - a;
                if (!(width > 0))
                    continue;
                for (var k = 0; k <= degree; k++)
                {
                    var along = a + width * k / degree;
                    if (!moved.HasFlag(near) && Changed(start, along, fixedU))
                        moved |= near;
                    if (!moved.HasFlag(far) && Changed(end, along, fixedU))
                        moved |= far;
                    if ((moved & (near | far)) == (near | far))
                        return;
                }
            }
        }

        bool Changed(double across, double along, bool fixedU)
        {
            var u = fixedU ? across : along;
            var v = fixedU ? along : across;
            var a = ReadFieldStation(u, v);
            var b = displaced.ReadFieldStation(u, v);
            var scale = Math.Max(1, Math.Max(a.OffsetFrom(default).MaximumMagnitude, b.OffsetFrom(default).MaximumMagnitude));
            return a.OffsetFrom(b).MaximumMagnitude > 1e-12 * scale;
        }
    }

    // OffsetField::apply uses nurbs/srf_tool/p1.rs::insert_knots, the batch
    // refiner. Basis alignment can fill open ends and insert full interior breaks.
    // Public knot editing still requires a strictly interior station and keeps
    // at least positional continuity at every edited knot.
    internal BSplineSurface RefineOffsetAxis(bool alongU, ReadOnlySpan<double> additions)
    {
        if (additions.IsEmpty)
            return this;
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var end = knots.Length - degree - 1;
        if (additions.Length > MaxAxisInsertions(alongU))
            throw new ArgumentException("The refined offset net would be too large.");

        // The descending merge keeps the prefix through knot p. An earlier
        // station would follow it out of order. Beyond the upper active end
        // the last blend would read control k past the newly allocated grid.
        if (additions[0] <= knots[0] || additions[0] < knots[degree] ||
            additions[^1] > knots[end] || additions[^1] >= knots[^1])
            throw new ArgumentException("The exterior knots cannot be merged into a common spline basis.");

        // A full break or active end may have degree + 1 copies. The surface
        // constructor checks the sorted vector and all final multiplicities.
        return RefineSortedKnots(alongU, additions);
    }

    // nurbs/knots.rs::find_span uses the first or last usable span outside the
    // active interval, skipping very short end spans except at an exact clamp.
    // The two supports may have equal outer knots but different active domains.
    private Point3d ReadFieldStation(double u, double v)
    {
        var count = DegreeU + DegreeV + 2;
        Span<double> scratch = count <= 64 ? stackalloc double[count] : new double[count];
        var basisU = scratch[..(DegreeU + 1)];
        var basisV = scratch[(DegreeU + 1)..];
        var firstU = Basis(KnotsU, DegreeU, u, basisU);
        var firstV = Basis(KnotsV, DegreeV, v, basisV);
        var first = firstU * ControlPointCountV + firstV;
        var (total, _, _, scale) = Weights.IsEmpty ? (1d, 0d, 0d, 1d) : SumWeights(first, basisU, basisV, [], []);
        var point = new Vector3d();
        for (var i = 0; i <= DegreeU; i++)
            for (var j = 0; j <= DegreeV; j++)
            {
                var at = first + i * ControlPointCountV + j;
                var weight = Weights.IsEmpty ? 1 : Weights[at] / scale;
                point = Accumulate(point, _controlPoints[at], default, basisU[i] * basisV[j] * weight / total);
            }
        if (!point.IsFinite)
            throw new ArithmeticException("The offset boundary cannot be evaluated at this station.");
        return point.AsPoint();

        static int Basis(ReadOnlySpan<double> knots, int degree, double parameter, Span<double> values)
        {
            var last = knots.Length - degree - 2;
            var span = SplineBasis.FindSpan(knots, degree, parameter);
            if (parameter <= knots[degree] && parameter != knots[0])
            {
                span = degree;
                while (span < last && knots[span + 1] < knots[span] + 1e-12)
                    span++;
            }
            if (parameter >= knots[last + 1] && parameter != knots[^1])
            {
                span = last;
                while (span > degree && knots[span + 1] < knots[span] + 1e-12)
                    span--;
            }
            return SplineBasis.EvaluateOnSpan(knots, parameter, values, [], span);
        }
    }
}
