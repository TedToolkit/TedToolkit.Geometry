// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_FitSrfApproxRemoveKnots and N_FitSrfRemovalBoundary in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Simplifies surface knots using error bounds on a supplied parameter grid.</summary>
    /// <param name="parametersU">At least two finite, nondecreasing U samples in the active domain.</param>
    /// <param name="parametersV">At least two finite, nondecreasing V samples in the active domain.</param>
    /// <param name="tolerance">The finite, nonnegative budget in Cartesian control units for polynomial surfaces or homogeneous control units for rational surfaces.</param>
    /// <param name="removeU">Whether to attempt U knot removal.</param>
    /// <param name="removeV">Whether to attempt V knot removal.</param>
    /// <returns>The simplified surface and numbers of U and V knot copies removed.</returns>
    /// <remarks>
    /// The error test uses sample ranges in the support of each candidate and all samples in the transverse direction.
    /// For rational surfaces, the stored weight scale participates in the four-dimensional error budget.
    /// Candidate removals must produce finite controls with positive weights.
    /// </remarks>
    /// <exception cref="ArgumentException">The sample grid is invalid or its size exceeds the available index range.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    public (BSplineSurface Surface, int RemovedU, int RemovedV) RemoveKnotsAtSamples(ReadOnlySpan<double> parametersU,
        ReadOnlySpan<double> parametersV, double tolerance, bool removeU = true, bool removeV = true)
    {
        ValidateDeviationTolerance(tolerance);
        ValidateKnotRemovalSamples(parametersU, DomainU, nameof(parametersU));
        ValidateKnotRemovalSamples(parametersV, DomainV, nameof(parametersV));
        if (!removeU && !removeV)
            return (this, 0, 0);
        if ((long)parametersU.Length * parametersV.Length > Array.MaxLength)
            throw new ArgumentException("The sample grid exceeds the supported array size.");

        var errors = new double[parametersU.Length * parametersV.Length];
        var result = RemoveGridApproximationKnots(parametersU.ToArray(), parametersV.ToArray(),
            errors, tolerance, removeU, removeV);
        return (result, ControlPointCountU - result.ControlPointCountU, ControlPointCountV - result.ControlPointCountV);
    }

    private static void ValidateKnotRemovalSamples(ReadOnlySpan<double> sites, (double Start, double End) domain, string name)
    {
        if (sites.Length < 2 || !(sites[0] >= domain.Start && sites[^1] <= domain.End))
            throw new ArgumentException("Supply at least two sites in the active parameter domain.", name);
        for (var i = 1; i < sites.Length; i++)
            if (!(sites[i] >= sites[i - 1]))
                throw new ArgumentException("The sample sites must be finite and nondecreasing.", name);
    }

    private BSplineSurface RemoveGridApproximationKnots(double[] u, double[] v, double[] errors, double tolerance,
        bool removeU = true, bool removeV = true)
    {
        var current = this;
        var trialErrors = new double[errors.Length];
        for (var i = 0; i < u.Length - 1; i++)
            Array.Clear(errors, i * v.Length, v.Length - 1);
        var boundsU = removeU ? new GridRemovalAxis(current, u, v, alongU: true) : null;
        var boundsV = removeV ? new GridRemovalAxis(current, v, u, alongU: false) : null;
        while (true)
        {
            var (indexU, residualU) = boundsU?.FindMinimum(current) ?? (-1, double.PositiveInfinity);
            var (indexV, residualV) = boundsV?.FindMinimum(current) ?? (-1, double.PositiveInfinity);
            if (indexU < 0 && indexV < 0)
                return current;
            var alongU = indexU >= 0 && residualU < residualV;
            var axis = (alongU ? boundsU : boundsV)!;
            var cross = alongU ? boundsV : boundsU;
            var index = alongU ? indexU : indexV;
            var knots = alongU ? current._knotsU : current._knotsV;
            var multiplicity = SplineKnots.CountCopiesEndingAt(knots, knots[index], index);
            Array.Copy(errors, trialErrors, errors.Length);
            if (axis.AccumulateErrors(current, index, multiplicity, trialErrors, tolerance))
            {
                var next = current.RecoverSurfaceRemoval(alongU, knots[index], batch: true).Surface;
                if (next is not null)
                {
                    current = next;
                    Array.Copy(trialErrors, errors, errors.Length);
                    axis.ShiftRemovingKnot(current, index, multiplicity);
                    var crossEnd = alongU ? next.ControlPointCountV - 1 : next.ControlPointCountU - 1;
                    cross?.RefreshBounds(current, cross.Degree + 1, crossEnd, index - axis.Degree, index - multiplicity);
                    continue;
                }
            }
            axis.Reject(index);
        }
    }

    private sealed class GridRemovalAxis
    {
        private readonly bool _alongU;
        private readonly double[] _sites;
        private readonly double[] _crossSites;
        private readonly int[] _firstSite;
        private readonly int[] _lastSite;
        private readonly GridRemovalScore?[] _scores;
        private readonly BSplineCurve.RemovalControl[] _line;
        private readonly BSplineCurve.RemovalControl[] _scratch;

        internal GridRemovalAxis(BSplineSurface surface, double[] sites, double[] crossSites, bool alongU)
        {
            _alongU = alongU;
            _sites = sites;
            _crossSites = crossSites;
            Degree = alongU ? surface.DegreeU : surface.DegreeV;
            var count = GetControlCount(surface);
            var knots = GetKnots(surface);
            _firstSite = new int[count];
            _lastSite = new int[count];
            _scores = new GridRemovalScore?[knots.Length];
            _line = new BSplineCurve.RemovalControl[Degree + 2];
            _scratch = new BSplineCurve.RemovalControl[Degree + 2];
            var from = 1;
            for (var i = 0; i < count; i++)
            {
                _firstSite[i] = from;
                while (from < _sites.Length - 1 && _sites[from] > knots[i] && _sites[from] <= knots[i + 1])
                    from++;
                var end = from;
                while (end < _sites.Length - 1 && _sites[end] < knots[i + Degree + 1])
                    end++;
                _lastSite[i] = end - 1;
            }
            RefreshBounds(surface, Degree + 1, count - 1, 0, GetCrossControlCount(surface) - 1);
        }

        internal int Degree { get; }

        internal (int Index, double Residual) FindMinimum(BSplineSurface surface)
        {
            var index = -1;
            var residual = double.PositiveInfinity;
            for (var i = Degree + 1; i < GetControlCount(surface); i++)
                if (_scores[i] is { Rejected: false } score && score.Maximum < residual)
                {
                    index = i;
                    residual = score.Maximum;
                }
            return (index, residual);
        }

        internal void Reject(int index) => _scores[index]!.Rejected = true;

        internal void RefreshBounds(BSplineSurface surface, int firstIndex, int lastIndex, int firstCross, int lastCross)
        {
            var knots = GetKnots(surface);
            var domain = _alongU ? surface.DomainU : surface.DomainV;
            var rational = surface._weights.Length != 0;
            var stride = _alongU ? surface.ControlPointCountV : 1;
            var spacing = _alongU ? 1 : surface.ControlPointCountV;
            for (var index = firstIndex; index <= lastIndex; index++)
            {
                if (knots[index] <= domain.Start || knots[index] >= domain.End ||
                    knots[index] == knots[index + 1] || _scores[index] is { Rejected: true })
                    continue;
                var score = _scores[index] ??= new(GetCrossControlCount(surface));
                var multiplicity = SplineKnots.CountCopiesEndingAt(knots, knots[index], index);
                var first = index - Degree;
                var last = index - multiplicity;
                var offset = first - 1;
                for (var cross = firstCross; cross <= lastCross; cross++)
                {
                    var weightPower = 0;
                    if (rational)
                    {
                        var maximum = 0d;
                        for (var row = offset; row <= last + 1; row++)
                            maximum = Math.Max(maximum, surface._weights[row * stride + cross * spacing]);
                        weightPower = Math.ILogB(maximum) + 1;
                    }
                    for (var row = offset; row <= last + 1; row++)
                    {
                        var controlIndex = row * stride + cross * spacing;
                        var point = surface._controlPoints[controlIndex];
                        var weight = rational ? Math.ScaleB(surface._weights[controlIndex], -weightPower) : 0;
                        var coordinates = new Vector3d(point.X, point.Y, point.Z);
                        _line[row - offset] = new(rational ? coordinates.Scale(weight) : coordinates, weight, controlIndex);
                    }
                    var (left, right, _, _) = SplineControlNet.RecoverKnotRemovalSides<BSplineCurve.RemovalControl>(
                        knots, Degree, _line, _scratch, first, last, 0, knots[index], BSplineCurve.RemovalControl.Recover);
                    var fromLeft = _scratch[left - offset - 1];
                    var fromRight = _scratch[right - offset + 1];
                    var residual = fromLeft.DistanceTo(fromRight);
                    if (right == left)
                    {
                        var fraction = (knots[index] - knots[left]) / (knots[left + Degree + 1] - knots[left]);
                        residual = _line[left - offset].DistanceTo(
                            BSplineCurve.RemovalControl.Combine(fromRight, fromLeft, fraction));
                    }
                    residual = Math.ScaleB(residual, weightPower);
                    // The native bound adds each refreshed line residual. Its ranking retains the largest residual seen.
                    score.Transverse[cross] += residual;
                    score.Maximum = Math.Max(score.Maximum, residual);
                }
            }
        }

        internal bool AccumulateErrors(BSplineSurface surface, int index, int multiplicity, double[] errors, double tolerance)
        {
            var knots = GetKnots(surface);
            var crossKnots = _alongU ? surface._knotsV : surface._knotsU;
            var crossDegree = _alongU ? surface.DegreeV : surface.DegreeU;
            var crossBounds = _scores[index]!.Transverse;
            var odd = (Degree + multiplicity) % 2 != 0;
            var middle = index - (Degree + multiplicity + 1) / 2;
            var leftWeight = 1d;
            var rightWeight = 0d;
            if (odd)
            {
                var knot = knots[index];
                var a = (knot - knots[middle]) / (knots[middle + Degree + 1] - knots[middle]);
                var b = (knot - knots[middle + 1]) / (knots[middle + Degree + 2] - knots[middle + 1]);
                var blend = a / (a + b);
                leftWeight = blend * a;
                rightWeight = (1 - blend) * (1 - b);
            }

            var lower = _firstSite[middle];
            var upper = _lastSite[middle + (odd ? 1 : 0)];
            if (lower > upper)
                return true;
            Span<double> basis = Degree < 64 ? stackalloc double[Degree + 1] : new double[Degree + 1];
            Span<double> crossBasis = crossDegree < 64 ? stackalloc double[crossDegree + 1] : new double[crossDegree + 1];
            var crossFactors = new double[_crossSites.Length];
            for (var i = 0; i < _crossSites.Length; i++)
            {
                var first = SplineBasis.Evaluate(crossKnots, _crossSites[i], crossBasis, [], SplineKnotSide.Left);
                for (var j = 0; j < crossBasis.Length; j++)
                    crossFactors[i] += crossBounds[first + j] * crossBasis[j];
            }
            for (var i = lower; i <= upper; i++)
            {
                var first = SplineBasis.Evaluate(knots, _sites[i], basis, [], SplineKnotSide.Left);
                var relative = middle - first;
                var weight = leftWeight * At(basis, relative);
                if (odd)
                    weight = Math.Abs(weight - rightWeight * At(basis, relative + 1));
                for (var j = 0; j < _crossSites.Length; j++)
                {
                    var offset = _alongU ? i * _crossSites.Length + j : j * _sites.Length + i;
                    errors[offset] += weight * crossFactors[j];
                    if (!(errors[offset] <= tolerance))
                        return false;
                }
            }
            return true;

            static double At(ReadOnlySpan<double> basis, int index) =>
                (uint)index < (uint)basis.Length ? basis[index] : 0;
        }

        internal void ShiftRemovingKnot(BSplineSurface surface, int removed, int multiplicity)
        {
            var knots = GetKnots(surface);
            var count = GetControlCount(surface);
            Array.Copy(_scores, removed + 1, _scores, removed, knots.Length - removed);
            _scores[knots.Length] = null;
            var first = Math.Max(Degree + 1, removed - Degree);
            var last = Math.Min(count - 1, removed + Degree - multiplicity);
            RefreshBounds(surface, first, last, 0, GetCrossControlCount(surface) - 1);
            for (var i = removed - Degree - 1; i <= removed - multiplicity; i++)
            {
                var end = _lastSite[i] + 1;
                while (end < _sites.Length && _sites[end] < knots[i + Degree + 1])
                    end++;
                _lastSite[i] = end - 1;
            }
            for (var i = removed - multiplicity + 1; i < count; i++)
            {
                _firstSite[i] = _firstSite[i + 1];
                _lastSite[i] = _lastSite[i + 1];
            }
        }

        private double[] GetKnots(BSplineSurface surface) => _alongU ? surface._knotsU : surface._knotsV;
        private int GetControlCount(BSplineSurface surface) => _alongU ? surface.ControlPointCountU : surface.ControlPointCountV;
        private int GetCrossControlCount(BSplineSurface surface) => _alongU ? surface.ControlPointCountV : surface.ControlPointCountU;
    }

    private sealed class GridRemovalScore(int transverseCount)
    {
        internal double[] Transverse { get; } = new double[transverseCount];
        internal double Maximum { get; set; }
        internal bool Rejected { get; set; }
    }
}
