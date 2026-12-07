// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Surface::side_diameter and Surface::length_across_side in surface/side.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>An enclosure of the length of an isocurve beyond one side of a surface rectangle.</summary>
/// <param name="Lower">The proved lower bound in model units.</param>
/// <param name="Upper">The proved upper bound in model units.</param>
/// <param name="Truncation">The portion of the enclosure's width proved to come from the chord-to-polygon gap.</param>
/// <param name="Rounding">An upper bound on the rest of the enclosure's width.</param>
/// <param name="Converged">Whether every leaf met the relative chord-to-polygon criterion at its representative values.</param>
/// <param name="Resolution">An allowance for changes to the source control coordinates at their stored precision.</param>
public readonly record struct SurfaceSideLength(double Lower, double Upper, double Truncation,
    double Rounding, bool Converged, double Resolution);

public sealed partial class BSplineSurface
{
    private const int SideLengthLeafLimit = 1 << 20;

    /// <summary>Encloses the diameter of one side of a UV rectangle in model space.</summary>
    /// <param name="side">One boundary of the rectangle.</param>
    /// <param name="domain">The closed UV rectangle in the active domain, or null for the full domain.</param>
    /// <returns>The witness-distance lower bound and the control-hull diameter upper bound.</returns>
    /// <remarks>The midpoint and both sides of separate knot spans contribute witnesses. The
    /// returned upper bound can be compared with a tolerance to establish that the side is a pole.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The side or UV rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">The side cannot be enclosed at the available precision.</exception>
    public (double Lower, double Upper) GetSideDiameter(SurfaceBoundarySides side, Bounds2d? domain = null)
    {
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        var (sideAxisU, fixedParameter) = ReadMeasureSide(side, bounds);
        var alongU = !sideAxisU;
        var range = alongU ? bounds.U : bounds.V;
        if (range.Length == 0)
            return (0, 0);
        var middle = double.Lerp(range.Min, range.Max, .5);
        var spans = ReadMeasureSpans(alongU, range, middle);
        var heldSpan = ReadHeldSpan(alongU, fixedParameter);
        var origin = ReadMeasurePoint(alongU, range.Min, fixedParameter);
        var scale = 0d;
        foreach (var (_, span) in spans)
            scale = Math.Max(scale, ReadMeasureScale(alongU, span, heldSpan, origin).Scale);
        if (scale == 0)
            return (0, 0);
        var samples = new List<RoundedVector3d>();
        var hull = new List<RoundedVector3d>();
        foreach (var (interval, span) in spans)
        {
            var controls = ExtractMeasurePiece(alongU, fixedParameter, heldSpan, interval, span, origin, scale);
            var points = ProjectMeasureControls(controls);
            samples.Add(points[0]);
            samples.Add(points[^1]);
            hull.AddRange(points);
        }
        var lower = Math.Max(0, ((Interval)Diameter(samples, false) * scale).Low);
        var upper = ((Interval)Diameter(hull, true) * scale).High;
        if (!double.IsFinite(upper) || !(lower <= upper))
            throw new ArithmeticException("The side diameter exceeds double precision.");
        return (lower, upper);
    }

    /// <summary>Encloses the isocurve length from a rectangle side's midpoint to the corresponding surface boundary.</summary>
    /// <param name="side">One boundary of the rectangle and the direction to measure away from it.</param>
    /// <param name="domain">The closed UV rectangle within this surface's active domain.</param>
    /// <param name="relativeTolerance">The chord-to-polygon target ratio, strictly between zero and one.</param>
    /// <returns>The length enclosure and subdivision diagnostics.</returns>
    /// <remarks>Each rational Bézier leaf lies between its chord length and its control polygon length.
    /// Each leaf is extracted directly from its original piece. Position breaks contribute separate arc lengths.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The side, rectangle, or relative tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The enclosure exceeds double precision or the subdivision budget.</exception>
    public SurfaceSideLength GetLengthAcrossSide(SurfaceBoundarySides side, Bounds2d domain, double relativeTolerance = 1e-8)
    {
        if (!(relativeTolerance > 0 && relativeTolerance < 1))
            throw new ArgumentOutOfRangeException(nameof(relativeTolerance));
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        var (alongU, start) = ReadMeasureSide(side, bounds);
        var transverse = alongU ? bounds.V : bounds.U;
        var fixedParameter = double.Lerp(transverse.Min, transverse.Max, .5);
        var end = side switch
        {
            SurfaceBoundarySides.MinimumU => DomainU.Start,
            SurfaceBoundarySides.MaximumU => DomainU.End,
            SurfaceBoundarySides.MinimumV => DomainV.Start,
            _ => DomainV.End,
        };
        if (start == end)
            return new(0, 0, 0, 0, true, 0);

        var range = new ParameterInterval(start, end);
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var heldSpan = ReadHeldSpan(alongU, fixedParameter);
        var unitKnots = new double[2 * (degree + 1)];
        unitKnots.AsSpan(degree + 1).Fill(1);
        Interval chords = default;
        Interval polygons = default;
        var leaves = 0;
        var converged = true;
        var resolution = 0d;
        var pending = new Stack<ParameterInterval>();
        foreach (var (interval, span) in ReadSpans(knots, degree, range))
        {
            var origin = ReadMeasurePoint(alongU, interval.Min, fixedParameter);
            var (scale, magnitude) = ReadMeasureScale(alongU, span, heldSpan, origin);
            resolution = Math.Max(resolution, 8 * degree * Math.Sqrt(3) * (double.BitIncrement(1d) - 1) / 2 * magnitude);
            if (scale == 0)
                continue;
            if (degree == 1 && HasLinearMeasureWeights(alongU, span, heldSpan))
            {
                var full = new ParameterInterval(knots[span], knots[span + 1]);
                var ends = ProjectMeasureControls(ExtractMeasurePiece(alongU, fixedParameter, heldSpan, full, span, origin, scale));
                var fraction = ((Interval)interval.Max).TightSubtract(interval.Min)
                    .TightDivide(((Interval)full.Max).TightSubtract(full.Min));
                var length = ReadNorm(ends[1] - ends[0]).TightMultiply(fraction).TightMultiply(scale);
                chords = chords.TightAdd(length);
                polygons = polygons.TightAdd(length);
                if (++leaves > SideLengthLeafLimit)
                    throw new ArithmeticException("The side length exceeds the subdivision budget.");
                continue;
            }
            var piece = ExtractMeasurePiece(alongU, fixedParameter, heldSpan, interval, span, origin, scale);
            pending.Push(new(0, 1));
            while (pending.TryPop(out var leaf))
            {
                var leafControls = leaf is { Min: 0, Max: 1 } ? piece :
                    ExtractAxis(piece, degree + 1, 1, 0, unitKnots, leaf.Min, leaf.Max, alongU: true);
                var points = ProjectMeasureControls(leafControls);
                var chord = ReadNorm(points[^1] - points[0]);
                Interval polygon = default;
                for (var i = 1; i < points.Length; i++)
                    polygon += ReadNorm(points[i] - points[i - 1]);
                var typicalChord = Midpoint(chord);
                var typicalPolygon = Midpoint(polygon);
                if (typicalPolygon - typicalChord > relativeTolerance * typicalChord)
                {
                    var mid = leaf.Midpoint;
                    if (leaf.Min < mid && mid < leaf.Max && leaf.Length > double.BitIncrement(1d) - 1)
                    {
                        pending.Push(new(mid, leaf.Max));
                        pending.Push(new(leaf.Min, mid));
                        continue;
                    }
                    converged = false;
                }
                if (++leaves > SideLengthLeafLimit)
                    throw new ArithmeticException("The side length exceeds the subdivision budget.");
                chords += chord * scale;
                polygons += polygon * scale;
            }
        }
        var lower = Math.Max(0, chords.Low);
        var upper = polygons.High;
        if (!double.IsFinite(upper) || !(lower <= upper))
            throw new ArithmeticException("The side length exceeds double precision.");
        var truncation = Math.Max(0, ((Interval)polygons.Low - chords.High).Low);
        var rounding = Math.Max(0, (((Interval)upper - lower) - truncation).High);
        return new(lower, upper, truncation, rounding, converged, resolution);
    }

    // A single degree-one span has constant Euclidean speed when its two control
    // planes have matching weights. Scale its full chord by the parameter difference,
    // before any subtraction of nearly coincident points on a short subinterval.
    private bool HasLinearMeasureWeights(bool alongU, int span, int heldSpan)
    {
        if (_weights.Length == 0)
            return true;
        var firstU = (alongU ? span : heldSpan) - DegreeU;
        var firstV = (alongU ? heldSpan : span) - DegreeV;
        var alongStride = alongU ? _countV : 1;
        var crossStride = alongU ? 1 : _countV;
        var crossDegree = alongU ? DegreeV : DegreeU;
        for (var i = 0; i <= crossDegree; i++)
        {
            var index = firstU * _countV + firstV + i * crossStride;
            if (_weights[index] != _weights[index + alongStride])
                return false;
        }
        return true;
    }

    private static (bool U, double Parameter) ReadMeasureSide(SurfaceBoundarySides side, Bounds2d bounds) => side switch
    {
        SurfaceBoundarySides.MinimumU => (true, bounds.Min.X),
        SurfaceBoundarySides.MaximumU => (true, bounds.Max.X),
        SurfaceBoundarySides.MinimumV => (false, bounds.Min.Y),
        SurfaceBoundarySides.MaximumV => (false, bounds.Max.Y),
        _ => throw new ArgumentOutOfRangeException(nameof(side), "Specify exactly one surface side."),
    };

    private (ParameterInterval Interval, int Span)[] ReadMeasureSpans(bool alongU, ParameterInterval range, double middle)
    {
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        return range.Min < middle && middle < range.Max
            ? [.. ReadSpans(knots, degree, new(range.Min, middle)), .. ReadSpans(knots, degree, new(middle, range.Max))]
            : ReadSpans(knots, degree, range);
    }

    private int ReadHeldSpan(bool alongU, double fixedParameter) =>
        SplineBasis.FindSpan(alongU ? _knotsV : _knotsU, alongU ? DegreeV : DegreeU, fixedParameter);

    private Point3d ReadMeasurePoint(bool alongU, double parameter, double fixedParameter) =>
        alongU ? Evaluate(parameter, fixedParameter) : Evaluate(fixedParameter, parameter);

    private (double Scale, double Magnitude) ReadMeasureScale(bool alongU, int span, int heldSpan, Point3d origin)
    {
        var firstU = (alongU ? span : heldSpan) - DegreeU;
        var firstV = (alongU ? heldSpan : span) - DegreeV;
        var scale = 0d;
        var magnitude = 0d;
        for (var u = 0; u <= DegreeU; u++)
        for (var v = 0; v <= DegreeV; v++)
        {
            var control = _controlPoints[(firstU + u) * _countV + firstV + v];
            scale = Math.Max(scale, control.OffsetFrom(origin).MaximumMagnitude);
            magnitude = Math.Max(magnitude, control.MaximumMagnitude);
        }
        if (!double.IsFinite(scale))
            throw new ArithmeticException("The side's local control net exceeds double precision.");
        // A binary scale keeps the division finite and keeps short-side roundoff local.
        return (scale == 0 ? 0 : Math.ScaleB(1, Math.Max(-1022, Math.ILogB(scale))), magnitude);
    }

    private RoundedSplineControl[] ExtractMeasurePiece(bool alongU, double fixedParameter, int heldSpan,
        ParameterInterval interval, int span, Point3d origin, double scale)
    {
        var fixedAxis = new ParameterInterval(fixedParameter);
        var box = alongU ? new Bounds2d(interval, fixedAxis) : new Bounds2d(fixedAxis, interval);
        var controls = ExtractSectionControls(this, box, alongU ? span : heldSpan, alongU ? heldSpan : span, origin, scale);
        var result = new RoundedSplineControl[(alongU ? DegreeU : DegreeV) + 1];
        var stride = alongU ? DegreeV + 1 : 1;
        for (var i = 0; i < result.Length; i++)
            result[i] = controls[i * stride];
        return result;
    }

    private static RoundedVector3d[] ProjectMeasureControls(RoundedSplineControl[] controls)
    {
        var points = new RoundedVector3d[controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var point = controls[i];
            points[i] = new(point.X.TightDivide(point.Weight), point.Y.TightDivide(point.Weight), point.Z.TightDivide(point.Weight));
            if (!(point.Weight.Low > 0) || !points[i].IsFinite)
                throw new ArithmeticException("A side control has no finite positive-weight enclosure.");
        }
        return points;
    }

    private static double Diameter(List<RoundedVector3d> points, bool upper)
    {
        var largest = 0d;
        for (var i = 0; i < points.Count; i++)
        for (var j = i + 1; j < points.Count; j++)
        {
            var length = ReadNorm(points[i] - points[j]);
            largest = Math.Max(largest, upper ? length.High : length.Low);
        }
        return largest;
    }

    private static Interval ReadNorm(RoundedVector3d vector)
    {
        var length = vector.Length();
        if (!length.IsFinite)
            throw new ArithmeticException("A side control distance exceeds double precision.");
        return length;
    }

    private static double Midpoint(Interval value) => double.Lerp(value.Low, value.High, .5);
}
