// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the ordered segments, domain, knots, and spline joining of SmCompositeCurve in USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>An oriented source curve in a composite.</summary>
/// <param name="Curve">The source curve with a finite natural parameter interval of positive width.</param>
/// <param name="Reversed">Whether traversal starts at the upper parameter bound.</param>
/// <param name="GapToNext">The optional stored distance from the traversal end to the next segment.</param>
public readonly record struct CompositeCurveSegment(ICurve3d Curve, bool Reversed = false, double? GapToNext = null);

/// <summary>The source location selected by a composite parameter and side.</summary>
/// <param name="SegmentIndex">The zero-based segment index in traversal order.</param>
/// <param name="SegmentParameter">The corresponding parameter on the source curve.</param>
/// <param name="Side">The side to evaluate on the source curve.</param>
/// <param name="ParameterScale">The signed derivative of the source parameter with respect to the composite parameter.</param>
public readonly record struct CompositeCurveLocation(int SegmentIndex, double SegmentParameter, SplineKnotSide Side, double ParameterScale);

/// <summary>An ordered traversal of bounded spatial curves with a concatenated parameter domain.</summary>
public sealed partial class CompositeCurve3d : ICurve3d
{
    private readonly CompositeCurveSegment[] _segments;
    private readonly double[] _boundaries;
    private readonly CurveParameterMap[] _maps;

    /// <summary>Copies the segment descriptors and concatenates their parameter intervals.</summary>
    /// <param name="segments">The ordered source curves. Their geometry and natural domains must remain stable while retained.</param>
    /// <param name="isClosed">Whether the traversal declares a connection from its end back to its start.</param>
    /// <remarks>
    /// The first segment starts at its original lower parameter bound. Each subsequent segment occupies its source width
    /// rounded to the composite grid. A stored gap and the closure flag are metadata. Curves may meet or have position jumps.
    /// </remarks>
    /// <exception cref="ArgumentException">A source curve, its nesting depth or interval, or a gap is invalid.</exception>
    /// <exception cref="ArithmeticException">The concatenated domain or a distinct knot cannot be represented.</exception>
    public CompositeCurve3d(ReadOnlySpan<CompositeCurveSegment> segments, bool isClosed = false)
    {
        _segments = segments.ToArray();
        _boundaries = new double[segments.Length + 1];
        _maps = new CurveParameterMap[segments.Length];
        IsClosed = isClosed;

        for (var i = 0; i < _segments.Length; i++)
        {
            var segment = _segments[i];
            if (segment.Curve is null || segment.GapToNext is { } gap && !(gap >= 0 && double.IsFinite(gap)))
                throw new ArgumentException("A segment requires a curve and a finite nonnegative gap when supplied.", nameof(segments));
            GeometryDepth = Math.Max(GeometryDepth, GeometryNesting.Include(segment.Curve, nameof(segments)));
            var source = ParameterInterval.FromEndpoints(segment.Curve.DomainStart, segment.Curve.DomainEnd);
            if (!(source.Length > 0 && double.IsFinite(source.Length)))
                throw new ArgumentException("A segment requires a finite natural interval of positive width.", nameof(segments));

            if (i == 0)
                _boundaries[0] = source.Min;
            var lower = _boundaries[i];
            var upper = i == 0 ? source.Max : lower + source.Length;
            if (!(lower < upper && double.IsFinite(upper - _boundaries[0])))
                throw new ArithmeticException("The composite parameter grid cannot represent this segment.");
            _boundaries[i + 1] = upper;
            _maps[i] = new(segment.Curve, source, new(lower, upper), segment.Reversed);
        }
    }

    /// <summary>The ordered source curves and traversal metadata.</summary>
    public ReadOnlySpan<CompositeCurveSegment> Segments => _segments;

    internal int GeometryDepth { get; }

    /// <summary>Whether the composite declares a closing joint.</summary>
    public bool IsClosed { get; }

    /// <summary>The concatenated parameter interval, or an empty interval when there are no segments.</summary>
    public ParameterInterval Domain => _segments.Length == 0 ? ParameterInterval.Empty : new(_boundaries[0], _boundaries[^1]);

    /// <inheritdoc/>
    public double DomainStart => Domain.Min;

    /// <inheritdoc/>
    public double DomainEnd => Domain.Max;

    /// <summary>Gets the interval occupied by a segment in composite parameters.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The segment index is outside the chain.</exception>
    public ParameterInterval GetSegmentDomain(int segmentIndex) => GetMap(segmentIndex).Target;

    /// <summary>Gets the stored outgoing gap of the preceding segment, including across a declared closing joint.</summary>
    /// <returns>The stored value, or null if it is absent or this is the start of an open chain.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The segment index is outside the chain.</exception>
    public double? GetGapBefore(int segmentIndex)
    {
        _ = GetMap(segmentIndex);
        if (segmentIndex == 0 && !IsClosed)
            return null;
        return _segments[segmentIndex == 0 ? _segments.Length - 1 : segmentIndex - 1].GapToNext;
    }

    /// <summary>Measures the distance from a segment's traversal end to the next segment's traversal start.</summary>
    /// <returns>The measured distance, or null after the last segment of an open chain.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The segment index is outside the chain.</exception>
    /// <exception cref="ArithmeticException">The endpoints or measured gap exceed the finite range.</exception>
    public double? MeasureGapAfter(int segmentIndex)
    {
        var last = GetMap(segmentIndex).Target.Max;
        var next = segmentIndex + 1;
        if (next == _segments.Length)
        {
            if (!IsClosed)
                return null;
            next = 0;
        }
        var end = Evaluate(last, SplineKnotSide.Left);
        var start = Evaluate(_maps[next].Target.Min, SplineKnotSide.Right);
        var distance = start.OffsetFrom(end).Length;
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The composite gap exceeds the finite range.");
        return distance;
    }

    /// <summary>Appends a segment, optionally declaring the new chain closed.</summary>
    /// <remarks>The previous last segment's stored gap is cleared because its next segment has changed.</remarks>
    /// <inheritdoc cref="CompositeCurve3d(ReadOnlySpan{CompositeCurveSegment}, bool)" path="/exception"/>
    public CompositeCurve3d Append(CompositeCurveSegment segment, bool closes = false)
    {
        var result = new CompositeCurveSegment[_segments.Length + 1];
        _segments.CopyTo(result, 0);
        if (_segments.Length != 0)
            result[^2] = result[^2] with { GapToNext = null };
        result[^1] = segment;
        return new(result, IsClosed || closes);
    }

    /// <summary>Prepends a segment, optionally declaring the new chain closed.</summary>
    /// <remarks>A declared closing joint to the new start clears the last segment's stored gap.</remarks>
    /// <inheritdoc cref="CompositeCurve3d(ReadOnlySpan{CompositeCurveSegment}, bool)" path="/exception"/>
    public CompositeCurve3d Prepend(CompositeCurveSegment segment, bool closes = false)
    {
        var result = new CompositeCurveSegment[_segments.Length + 1];
        result[0] = segment;
        _segments.CopyTo(result, 1);
        var closed = IsClosed || closes;
        if (_segments.Length != 0 && closed)
            result[^1] = result[^1] with { GapToNext = null };
        return new(result, closed);
    }

    /// <summary>Returns sorted distinct active knots and segment boundaries in composite parameters.</summary>
    /// <param name="interval">The optional inclusive filter. It can extend outside the composite domain.</param>
    /// <returns>The matching parameters, or an empty array for an empty composite or a disjoint filter.</returns>
    /// <remarks>For other source curve types the segment endpoints are included. A joined spline carries its own knot multiplicities.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The filter endpoints are nonfinite or reversed.</exception>
    public double[] GetKnots(ParameterInterval? interval = null)
    {
        var result = new List<double>();
        var filter = interval ?? Domain;
        if (filter.IsInitial || _segments.Length == 0)
            return [];
        if (!(filter.Min <= filter.Max && double.IsFinite(filter.Min) && double.IsFinite(filter.Max)))
            throw new ArgumentOutOfRangeException(nameof(interval));

        Add(_boundaries[0]);
        foreach (var map in _maps)
        {
            if (map.Target.Max < filter.Min)
                continue;
            if (map.Target.Min > filter.Max)
                break;
            foreach (var parameter in map.MappedKnots)
                Add(parameter);
            Add(map.Target.Max);
        }
        return result.ToArray();

        void Add(double parameter)
        {
            if (filter.Contains(parameter))
                result.Add(parameter);
        }
    }

    /// <summary>Maps a composite parameter and side to a source curve.</summary>
    /// <remarks>Interior joints select the preceding segment from the left and the following one from the right.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid, or the composite is empty.</exception>
    public CompositeCurveLocation Locate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        if (_segments.Length == 0 || !(DomainStart <= parameter && parameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));

        var index = Array.BinarySearch(_boundaries, parameter);
        if (index < 0)
            index = ~index - 1;
        else if (index == _segments.Length || index > 0 && side == SplineKnotSide.Left)
            index--;
        var map = _maps[index];
        if (parameter == map.Target.Min)
            side = SplineKnotSide.Right;
        else if (parameter == map.Target.Max)
            side = SplineKnotSide.Left;
        if (map.Reversed)
            side = side == SplineKnotSide.Left ? SplineKnotSide.Right : SplineKnotSide.Left;
        return new(index, map.ToSource(parameter), side, map.SourceScale);
    }

    /// <inheritdoc/>
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var location = Locate(parameter, side);
        var point = _segments[location.SegmentIndex].Curve.Evaluate(location.SegmentParameter, location.Side);
        if (!point.IsFinite)
            throw new ArithmeticException("The composite position exceeds the finite range.");
        return point;
    }

    /// <inheritdoc/>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var location = Locate(parameter, side);
        var jet = _segments[location.SegmentIndex].Curve.EvaluateJet(location.SegmentParameter, location.Side);
        var scale = location.ParameterScale;
        var square = scale * scale;
        var first = jet.FirstDerivative.Scale(scale);
        var second = jet.SecondDerivative.Scale(square);
        var third = jet.ThirdDerivative?.Scale(square * scale);
        if (!jet.Position.IsFinite || !first.IsFinite || !second.IsFinite || third is { IsFinite: false })
            throw new ArithmeticException("A composite position or derivative exceeds the finite range.");
        return new(jet.Position, first, second, third);
    }

    /// <summary>Joins convertible segments into one Cartesian B-spline.</summary>
    /// <param name="spline">The joined curve on success, otherwise null.</param>
    /// <returns>False for an empty chain, a source without a parameter-preserving conversion, an excessive gap, or an unrepresentable join.</returns>
    /// <remarks>Uses the endpoint gap and snapping rules of <see cref="BSplineCurve.Join"/>. Stored gaps are metadata.</remarks>
    public bool TryToBSplineCurve([NotNullWhen(true)] out BSplineCurve? spline)
    {
        spline = null;
        if (_segments.Length == 0)
            return false;
        try
        {
            var segments = new BSplineJoinSegment[_segments.Length];
            for (var i = 0; i < segments.Length; i++)
            {
                var converted = ConvertExact(_segments[i].Curve);
                if (converted is null)
                    return false;
                var map = _maps[i];
                if (map.Source.Length != map.Target.Length)
                    converted = converted.Reparameterize(map.Target);
                segments[i] = new(converted, _segments[i].Reversed);
            }
            spline = BSplineCurve.Join(segments);
            return spline is not null;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static BSplineCurve? ConvertExact(ICurve3d source) => source switch
    {
        BSplineCurve curve => curve,
        HomogeneousBSplineCurve homogeneous when homogeneous.TryToBSplineCurve(out var curve) => curve,
        CompositeCurve3d composite when composite.TryToBSplineCurve(out var curve) => curve,
        LineSegment3d line => line.ToBSplineCurve(),
        HermiteCurve3d hermite => hermite.ToBSplineCurve(),
        Parabola3d parabola => parabola.ToBSplineCurve(),
        _ => null,
    };

    internal void ValidateFiniteProjection(ParameterInterval domain)
    {
        for (var i = 0; i < _maps.Length; i++)
        {
            var curve = _segments[i].Curve;
            if (curve is not (HomogeneousBSplineCurve or CompositeCurve3d or OffsetCurve3d) ||
                !TryGetSlice(i, domain, out _, out var interval))
                continue;
            if (interval.Length == 0)
                continue;
            CurveApproximation.ValidateFiniteProjection(curve, interval);
        }
    }

    internal bool TryGetSlice(int index, ParameterInterval interval, out ParameterInterval target, out ParameterInterval source)
    {
        var map = _maps[index];
        var lower = Math.Max(interval.Min, map.Target.Min);
        var upper = Math.Min(interval.Max, map.Target.Max);
        target = source = ParameterInterval.Empty;
        if (!(lower < upper))
            return false;
        target = new(lower, upper);
        source = new(map.ToSource(lower), map.ToSource(upper));
        return true;
    }

    private ParameterInterval ValidateSubinterval(ParameterInterval? interval)
    {
        var domain = interval ?? Domain;
        if (!(DomainStart <= domain.Min && domain.Min <= domain.Max && domain.Max <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval), "The interval must be contained in the composite domain.");
        return domain;
    }

    private CurveParameterMap GetMap(int index)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(index);
        ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(index, _maps.Length);
        return _maps[index];
    }
}
