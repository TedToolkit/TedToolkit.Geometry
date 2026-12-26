// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the authoritative homogeneous enclosures in SolidCore's ssi/src/patch.rs and patches/piece.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

/// <summary>An interval homogeneous Bézier net before nominal Cartesian projection.</summary>
internal sealed partial class SplineIntersectionControlProof
{
    private readonly RoundedSplineControl[] _controls;
    private readonly Point3d _origin;
    private readonly int _degreeU;
    private readonly int _degreeV;
    private readonly bool _rational;

    internal SplineIntersectionControlProof(RoundedSplineControl[] controls, Point3d origin, int degreeU, int degreeV,
        bool rational)
    {
        _controls = controls;
        _origin = origin;
        _degreeU = degreeU;
        _degreeV = degreeV;
        _rational = rational;
        if (!rational)
            for (var i = 0; i < controls.Length; i++)
                controls[i] = controls[i] with { Weight = 1 };

        if (!controls.All(c => c.Weight.Low > 0 && c.Weight.IsFinite && c.X.IsFinite && c.Y.IsFinite && c.Z.IsFinite))
            throw new ArithmeticException("The spline intersection cell has no finite homogeneous enclosure with positive weights.");

        var first = ReadWorld(controls[0]);
        var x = first.X;
        var y = first.Y;
        var z = first.Z;
        foreach (var control in controls.AsSpan(1))
        {
            var point = ReadWorld(control);
            x = x.Hull(point.X);
            y = y.Hull(point.Y);
            z = z.Hull(point.Z);
        }
        if (!CertifiedSplinePieceBounds.TryMakeBounds(x, y, z, out var hull))
            throw new ArithmeticException("The spline intersection cell has no finite Cartesian enclosure.");
        Hull = hull;
    }

    internal Bounds3d Hull { get; }

    internal RoundedVector3d ReadWorldControl(int index) => ReadWorld(_controls[index]);

    private RoundedVector3d ReadWorld(RoundedSplineControl control) => new(
        control.X.TightDivide(control.Weight).TightAdd(_origin.X),
        control.Y.TightDivide(control.Weight).TightAdd(_origin.Y),
        control.Z.TightDivide(control.Weight).TightAdd(_origin.Z));

    internal SplineFieldSourceProof ReadPlaneFieldProof(Frame3d frame)
    {
        var origin = new RoundedVector3d(DirectedDifference(_origin.X, frame.Origin.X),
            DirectedDifference(_origin.Y, frame.Origin.Y), DirectedDifference(_origin.Z, frame.Origin.Z));
        var lower = double.PositiveInfinity;
        var upper = double.NegativeInfinity;
        var scaleLower = 0d;
        var scaleUpper = 0d;
        var coefficients = new Interval[_controls.Length];
        for (var i = 0; i < _controls.Length; i++)
        {
            // The stored homogeneous coordinates have already been recentered and scaled.
            // Change the origin before the plane-frame dot products, retaining the weight.
            var (x, y, z) = ReadLocalFieldPoint(_controls[i], origin, frame);
            if (!x.IsFinite || !y.IsFinite || !z.IsFinite)
                return new(SplineImplicitFieldRelation.Unresolved, false, FieldZeroProof.Unresolved);
            coefficients[i] = z;
            lower = Math.Min(lower, z.Low);
            upper = Math.Max(upper, z.High);
            scaleLower = Math.Max(scaleLower, Math.Max(MinimumMagnitude(x), Math.Max(MinimumMagnitude(y), MinimumMagnitude(z))));
            scaleUpper = Math.Max(scaleUpper, Math.Max(x.Magnitude, Math.Max(y.Magnitude, z.Magnitude)));
        }

        // Native field::relate_field uses the maximum local homogeneous coordinate
        // for a plane's term scale. Certify the relative comparisons in the safe directions.
        var on = ((Interval)scaleLower).TightMultiply(1e-9).Low;
        var clear = ((Interval)scaleUpper).TightMultiply(1e-12).High;
        var relation = scaleLower > 0 && Math.Max(Math.Abs(lower), Math.Abs(upper)) <= on
            ? SplineImplicitFieldRelation.OnSurface
            : lower > clear || upper < -clear ? SplineImplicitFieldRelation.Separated : SplineImplicitFieldRelation.Unresolved;
        return new(relation, lower > 0 || upper < 0, new FieldZeroProof(_degreeU, _degreeV, coefficients));
    }

    internal ParameterInterval? Project(Point3d reference, Vector3d axis)
    {
        var origin = new RoundedVector3d(((Interval)_origin.X).TightSubtract(reference.X),
            ((Interval)_origin.Y).TightSubtract(reference.Y), ((Interval)_origin.Z).TightSubtract(reference.Z));
        var offset = Dot(origin, axis);
        var range = ReadProjection(_controls[0]);
        foreach (var control in _controls.AsSpan(1))
            range = range.Hull(ReadProjection(control));
        return range.IsFinite ? new(range.Low, range.High) : null;

        Interval ReadProjection(RoundedSplineControl control) =>
            Dot(new(control.X, control.Y, control.Z), axis).TightDivide(control.Weight).TightAdd(offset);
    }

    internal Interval DerivativeRange(Vector3d axis, bool alongU)
    {
        var countV = _degreeV + 1;
        var degree = alongU ? _degreeU : _degreeV;
        var stride = alongU ? countV : 1;
        var lineCount = alongU ? countV : _degreeU + 1;
        var values = Array.ConvertAll(_controls, c => Dot(new(c.X, c.Y, c.Z), axis));
        var positions = values[0].TightDivide(_controls[0].Weight);
        var weights = _controls[0].Weight;
        for (var i = 1; i < values.Length; i++)
        {
            positions = positions.Hull(values[i].TightDivide(_controls[i].Weight));
            weights = weights.Hull(_controls[i].Weight);
        }

        var derivative = new Interval(double.PositiveInfinity, double.NegativeInfinity);
        for (var line = 0; line < lineCount; line++)
        {
            var index = alongU ? line : line * countV;
            for (var i = 0; i < degree; i++, index += stride)
            {
                var next = index + stride;
                var slope = values[next].TightSubtract(values[index]);
                if (_rational)
                    slope = slope.TightSubtract(positions.TightMultiply(
                        _controls[next].Weight.TightSubtract(_controls[index].Weight))).TightDivide(weights);
                derivative = derivative.Hull(slope.TightMultiply(degree));
            }
        }
        return derivative;
    }

    internal bool TryGetNormalCone(Vector3d axis, out SurfaceNormalCone3d cone) =>
        BSplineSurface.TryCertifyIntersectionCone(_controls, _degreeU, _degreeV, _rational, axis, out cone);

    internal SplineIntersectionControlProof Restrict(Bounds2d source, Bounds2d domain)
    {
        if (source == domain)
            return this;
        var controls = _controls;
        controls = RestrictAxis(controls, source.U, domain.U, alongU: true);
        controls = RestrictAxis(controls, source.V, domain.V, alongU: false);
        return new(controls, _origin, _degreeU, _degreeV, _rational);
    }

    private RoundedSplineControl[] RestrictAxis(RoundedSplineControl[] controls, ParameterInterval source,
        ParameterInterval domain, bool alongU)
    {
        if (source == domain)
            return controls;
        var midpoint = Midpoint(source.Min, source.Max);
        if (midpoint.Low == midpoint.High &&
            (domain.Min == source.Min && domain.Max == midpoint.Low || domain.Min == midpoint.Low && domain.Max == source.Max))
        {
            // Exact normalized Bezier halving is the ordinary SSI subdivision. Native halves use
            // directed half sums of the old pole bounds, without an interval knot-ratio round trip.
            var data = Array.ConvertAll(controls, control => new MidpointControl(control));
            var (left, right) = BSplineSurface.BisectControlGrid(data, _degreeU, _degreeV, alongU);
            return Array.ConvertAll(domain.Min == source.Min ? left : right, control => control.Value);
        }
        var degree = alongU ? _degreeU : _degreeV;
        Span<double> knots = stackalloc double[2 * (degree + 1)];
        knots[..(degree + 1)].Fill(source.Min);
        knots[(degree + 1)..].Fill(source.Max);
        return BSplineSurface.ExtractAxis(controls, _degreeU + 1, _degreeV + 1, 0, knots, domain.Min, domain.Max, alongU);
    }

    // Native piece.rs::ivl_half: exact TwoSum residual followed by a directed binary half.
    // Equal intervals are closed under a midpoint, including interval-valued poles.
    private static Interval Midpoint(Interval a, Interval b)
    {
        if (a == b)
            return a;
        var low = HalfDirected(Sum(a.Low, b.Low).Low, upper: false);
        var high = HalfDirected(Sum(a.High, b.High).High, upper: true);
        if (double.IsFinite(low) && double.IsFinite(high))
            return new(low, high);
        // A sum of large finite doubles can overflow although its midpoint is finite.
        return new(Sum(HalfDirected(a.Low, false), HalfDirected(b.Low, false)).Low,
            Sum(HalfDirected(a.High, true), HalfDirected(b.High, true)).High);

        static double HalfDirected(double value, bool upper)
        {
            if (!double.IsFinite(value))
                return value;
            var half = .5 * value;
            // Multiplication by a power of two is exact except where the significand enters the
            // subnormal range. Doubling a subnormal half is exact and reveals the rounding sign.
            if (Math.Abs(value) >= 2 * Math.ScaleB(1d, -1022))
                return half;
            var twice = 2 * half;
            return upper && twice < value ? Math.BitIncrement(half) :
                !upper && twice > value ? Math.BitDecrement(half) : half;
        }
    }

    internal static Interval DirectedDifference(double a, double b) => Sum(a, -b);

    private static Interval Sum(double a, double b)
    {
        if (!double.IsFinite(a) || !double.IsFinite(b))
            return Interval.Whole;
        var sum = a + b;
        if (a == 0 || b == 0 || a == -b)
            return sum;
        // The bounded magnitude condition is the same as native geom/certified.rs::sum_bounds.
        if (Math.Max(Math.Abs(a), Math.Abs(b)) > 1e300)
            return new(Math.BitDecrement(sum), Math.BitIncrement(sum));
        var recoveredB = sum - a;
        var residual = (a - (sum - recoveredB)) + (b - recoveredB);
        return new(residual < 0 ? Math.BitDecrement(sum) : sum, residual > 0 ? Math.BitIncrement(sum) : sum);
    }

    private readonly record struct MidpointControl(RoundedSplineControl Value) : ISplineControl<MidpointControl>
    {
        public static MidpointControl Blend(MidpointControl a, MidpointControl b, double fraction) => fraction == .5
            ? new(new(Midpoint(a.Value.X, b.Value.X), Midpoint(a.Value.Y, b.Value.Y),
                Midpoint(a.Value.Z, b.Value.Z), Midpoint(a.Value.Weight, b.Value.Weight)))
            : new(RoundedSplineControl.Blend(a.Value, b.Value, fraction));

        public static MidpointControl Blend(MidpointControl a, MidpointControl b, double parameter, double lower, double upper) =>
            new(RoundedSplineControl.Blend(a.Value, b.Value, parameter, lower, upper));
    }

    private static Interval Dot(RoundedVector3d vector, Vector3d axis) =>
        vector.X.TightMultiply(axis.X).TightAdd(vector.Y.TightMultiply(axis.Y)).TightAdd(vector.Z.TightMultiply(axis.Z));
}

internal readonly record struct SplineFieldSourceProof(SplineImplicitFieldRelation Relation, bool StrictlyOneSign,
    SplineIntersectionControlProof.FieldZeroProof? FieldZeros = null);
