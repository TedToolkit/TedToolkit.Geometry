// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_SrfInsertKnot, N_SrfInsertKnots, and the SMLib surface insertion entry points
// in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Inserts an interior U knot the requested number of times while preserving the surface.</summary>
    /// <param name="parameter">A finite parameter strictly inside the active U domain.</param>
    /// <param name="count">The number of copies to add. Zero returns this surface.</param>
    /// <exception cref="ArgumentOutOfRangeException">The count is invalid or a nonzero insertion is outside the open domain.</exception>
    /// <exception cref="ArgumentException">The resulting multiplicity exceeds the U degree.</exception>
    public BSplineSurface InsertKnotU(double parameter, int count = 1) => InsertKnot(true, parameter, count);

    /// <summary>Inserts an interior V knot the requested number of times while preserving the surface.</summary>
    /// <param name="parameter">A finite parameter strictly inside the active V domain.</param>
    /// <param name="count">The number of copies to add. Zero returns this surface.</param>
    /// <exception cref="ArgumentOutOfRangeException">The count is invalid or a nonzero insertion is outside the open domain.</exception>
    /// <exception cref="ArgumentException">The resulting multiplicity exceeds the V degree.</exception>
    public BSplineSurface InsertKnotV(double parameter, int count = 1) => InsertKnot(false, parameter, count);

    /// <summary>Inserts U knots while preserving the parameterized surface.</summary>
    /// <param name="knotsToInsert">Interior U parameters in any order. Repetition increases multiplicity.</param>
    /// <returns>The same surface instance when the sequence is empty.</returns>
    /// <exception cref="ArgumentException">A knot is outside the open domain or would exceed the U degree in multiplicity, or the refined grid is too large.</exception>
    public BSplineSurface InsertKnotsU(ReadOnlySpan<double> knotsToInsert) => InsertKnots(true, knotsToInsert);

    /// <summary>Inserts V knots while preserving the parameterized surface.</summary>
    /// <param name="knotsToInsert">Interior V parameters in any order. Repetition increases multiplicity.</param>
    /// <returns>The same surface instance when the sequence is empty.</returns>
    /// <exception cref="ArgumentException">A knot is outside the open domain or would exceed the V degree in multiplicity, or the refined grid is too large.</exception>
    public BSplineSurface InsertKnotsV(ReadOnlySpan<double> knotsToInsert) => InsertKnots(false, knotsToInsert);

    /// <summary>Distributes distinct new knots over the selected U interval.</summary>
    /// <param name="count">The number of knots to insert. Zero returns this surface.</param>
    /// <param name="interval">A subinterval of the active U domain, or null for the full active domain.</param>
    /// <exception cref="ArgumentOutOfRangeException">The count is negative or exceeds the capacity of the control grid.</exception>
    /// <exception cref="ArgumentException">The interval is invalid or has too few distinct representable positions.</exception>
    public BSplineSurface InsertKnotsU(int count, ParameterInterval? interval = null) => DistributeKnots(true, count, interval);

    /// <summary>Distributes distinct new knots over the selected V interval.</summary>
    /// <param name="count">The number of knots to insert. Zero returns this surface.</param>
    /// <param name="interval">A subinterval of the active V domain, or null for the full active domain.</param>
    /// <exception cref="ArgumentOutOfRangeException">The count is negative or exceeds the capacity of the control grid.</exception>
    /// <exception cref="ArgumentException">The interval is invalid or has too few distinct representable positions.</exception>
    public BSplineSurface InsertKnotsV(int count, ParameterInterval? interval = null) => DistributeKnots(false, count, interval);

    /// <summary>Inserts U knots based on sampled distances between constant-U sections.</summary>
    /// <param name="distance">The finite positive target distance in model units.</param>
    /// <returns>The refined surface, or this instance when no knots are needed.</returns>
    /// <remarks>Each active span at least 1e-6 parameter units wide gets the floor of its distance estimate divided by the target distance.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance is invalid or the resulting grid would be too large.</exception>
    /// <exception cref="ArithmeticException">The distance estimate or the inserted parameters cannot be represented.</exception>
    public BSplineSurface InsertKnotsUByDistance(double distance) => InsertKnotsByDistance(true, distance);

    /// <summary>Inserts V knots based on sampled distances between constant-V sections.</summary>
    /// <param name="distance">The finite positive target distance in model units.</param>
    /// <returns>The refined surface, or this instance when no knots are needed.</returns>
    /// <remarks>Each active span at least 1e-6 parameter units wide gets the floor of its distance estimate divided by the target distance.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance is invalid or the resulting grid would be too large.</exception>
    /// <exception cref="ArithmeticException">The distance estimate or the inserted parameters cannot be represented.</exception>
    public BSplineSurface InsertKnotsVByDistance(double distance) => InsertKnotsByDistance(false, distance);

    private BSplineSurface InsertKnot(bool alongU, double parameter, int count)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        if (count == 0)
            return this;
        var degree = alongU ? DegreeU : DegreeV;
        ArgumentOutOfRangeException.ThrowIfGreaterThan(count, Math.Min(degree, MaxAxisInsertions(alongU)));
        var domain = alongU ? DomainU : DomainV;
        if (!(domain.Start < parameter && parameter < domain.End))
            throw new ArgumentOutOfRangeException(nameof(parameter), "The knot must be strictly inside the active domain.");

        Span<double> insertions = count <= 64 ? stackalloc double[count] : new double[count];
        insertions.Fill(parameter);
        return InsertSortedKnots(alongU, insertions, nameof(parameter));
    }

    private BSplineSurface InsertKnots(bool alongU, ReadOnlySpan<double> knotsToInsert)
    {
        if (knotsToInsert.IsEmpty)
            return this;
        if (knotsToInsert.Length > MaxAxisInsertions(alongU))
            throw new ArgumentException("The refined control grid would be too large.", nameof(knotsToInsert));
        var domain = alongU ? DomainU : DomainV;
        foreach (var value in knotsToInsert)
            if (!(domain.Start < value && value < domain.End))
                throw new ArgumentException("Each knot must be strictly inside the active domain.", nameof(knotsToInsert));

        var sorted = knotsToInsert.ToArray();
        Array.Sort(sorted);
        return InsertSortedKnots(alongU, sorted, nameof(knotsToInsert));
    }

    private BSplineSurface DistributeKnots(bool alongU, int count, ParameterInterval? interval)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(count);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(count, MaxAxisInsertions(alongU));
        if (count == 0)
            return this;
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var active = knots.AsSpan(degree, knots.Length - 2 * degree);
        var region = interval ?? new ParameterInterval(active[0], active[^1]);
        if (!SplineKnots.TryDistributeInsertions(active, region, count, out var insertions))
            throw new ArgumentException("The interval cannot accommodate the requested knot count.", nameof(interval));
        return InsertSortedKnots(alongU, insertions, nameof(count));
    }

    private BSplineSurface InsertKnotsByDistance(bool alongU, double distance)
    {
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var across = alongU ? DomainV : DomainU;
        var sampleRange = new ParameterInterval(across.Start, across.End);
        var insertions = SplineKnots.PlanDistanceInsertions(knots, degree, distance,
            (lower, upper) => SampleIsoCurveDistance(alongU, new(lower, upper), sampleRange, 5, 4), MaxAxisInsertions(alongU));
        return insertions.Length == 0 ? this : InsertSortedKnots(alongU, insertions, nameof(distance));
    }

    private int MaxAxisInsertions(bool alongU)
    {
        var knotCount = alongU ? _knotsU.Length : _knotsV.Length;
        var transverseCount = alongU ? _countV : ControlPointCountU;
        return Math.Min(Array.MaxLength - knotCount, (Array.MaxLength - _controlPoints.Length) / transverseCount);
    }

    private BSplineSurface InsertSortedKnots(bool alongU, ReadOnlySpan<double> insertions, string argument)
    {
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        SplineKnots.ValidateCurveInsertions(knots, degree, insertions, degree, argument);
        return RefineSortedKnots(alongU, insertions);
    }

    private BSplineSurface RefineSortedKnots(bool alongU, ReadOnlySpan<double> insertions)
    {
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var transverseCount = alongU ? _countV : ControlPointCountU;
        var points = new Point3d[_controlPoints.Length + insertions.Length * transverseCount];
        var weights = _weights.Length == 0 ? [] : new double[points.Length];
        var targetCountV = alongU ? _countV : _countV + insertions.Length;
        var refined = SplineKnots.RefineCurve(knots, degree, insertions,
            new SurfaceRefinementControls(this, points, weights, alongU, targetCountV));
        return FromControlNet(DegreeU, DegreeV, points, alongU ? refined : _knotsU, alongU ? _knotsV : refined, weights);
    }

    private readonly struct SurfaceRefinementControls(
        BSplineSurface source, Point3d[] points, double[] weights, bool alongU, int targetCountV)
        : SplineKnots.IRefinementControls
    {
        public void CopyFromSource(int from, int to, int count) =>
            Copy(source._controlPoints, source._weights, source._countV, from, to, count);

        public void CopyWithinTarget(int from, int to) =>
            Copy(points, weights, targetCountV, from, to, 1);

        public void Blend(int index, double leftDistance, double rightDistance, double width)
        {
            var transverseCount = alongU ? targetCountV : source.ControlPointCountU;
            var stride = alongU ? 1 : targetCountV;
            var first = alongU ? index * targetCountV : index;
            var second = first + (alongU ? targetCountV : 1);
            var rational = weights.Length != 0;
            for (var i = 0; i < transverseCount; i++, first += stride, second += stride)
            {
                var (point, weight) = SplineControlNet.BlendCartesian(points[first], points[second],
                    rational ? weights[first] : 1, rational ? weights[second] : 1, leftDistance, rightDistance, width);
                points[first] = point;
                if (rational)
                    weights[first] = weight;
            }
        }

        private void Copy(Point3d[] inputPoints, double[] inputWeights, int inputCountV, int from, int to, int count)
        {
            if (alongU)
            {
                CopyBlock(inputPoints, inputWeights, from * inputCountV, to * targetCountV, count * targetCountV);
                return;
            }

            for (var row = 0; row < source.ControlPointCountU; row++)
                CopyBlock(inputPoints, inputWeights, row * inputCountV + from, row * targetCountV + to, count);
        }

        private void CopyBlock(Point3d[] inputPoints, double[] inputWeights, int start, int target, int length)
        {
            inputPoints.AsSpan(start, length).CopyTo(points.AsSpan(target));
            if (weights.Length != 0)
                inputWeights.AsSpan(start, length).CopyTo(weights.AsSpan(target));
        }
    }
}
