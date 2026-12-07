// Adapts the offset branch of SolidCore's surface/surface/exact_pieces.rs::certified_lift. See NOTICE.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public sealed partial class OffsetSurface3d
{
    private const int LiftMaxDepth = 52;
    private const int LiftMaxParts = 1 << 16;

    /// <summary>Proves a uniform model-space deviation between a UV lift on this offset and a spatial curve.</summary>
    /// <param name="parameterCurve">The UV line, spline or conic with the same parameter as the spatial curve.</param>
    /// <param name="spatialCurve">The line, spline or conic to compare with the lift.</param>
    /// <param name="interval">A positive-length interval contained in both curve domains.</param>
    /// <param name="maximumDeviation">The nonnegative finite distance to prove.</param>
    /// <param name="certifiedDeviation">The outward-rounded upper bound on success.</param>
    /// <returns>True when the full interval is certified within the supplied distance.</returns>
    /// <remarks>
    /// The basis can be a plane, cylinder, cone, sphere, ring torus, supported extrusion or placed
    /// revolution, or a Cartesian or homogeneous B-spline surface. UV coordinates on a spline basis
    /// are clamped to its active rectangle. The certificate accounts for both limits of an offset crease.
    /// For nested offsets, each nonzero displacement follows the oriented normal of its immediate basis.
    /// </remarks>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or deviation is invalid.</exception>
    public bool TryCertifyLift(ICurve2d parameterCurve, ICurve3d spatialCurve, ParameterInterval interval,
        double maximumDeviation, out double certifiedDeviation)
    {
        ArgumentNullException.ThrowIfNull(parameterCurve);
        ArgumentNullException.ThrowIfNull(spatialCurve);
        if (!double.IsFinite(interval.Length) || !(interval.Length > 0) ||
            interval.Min < Math.Max(parameterCurve.DomainStart, spatialCurve.DomainStart) ||
            interval.Max > Math.Min(parameterCurve.DomainEnd, spatialCurve.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!(maximumDeviation >= 0 && double.IsFinite(maximumDeviation)))
            throw new ArgumentOutOfRangeException(nameof(maximumDeviation));
        certifiedDeviation = 0;
        Point3d origin;
        try
        {
            origin = spatialCurve.Evaluate(interval.Min, SplineKnotSide.Right);
        }
        catch (ArithmeticException)
        {
            return false;
        }
        if (!origin.IsFinite || OffsetSurfaceBox.Create(this, origin, parameterCurve, interval) is not { } box)
            return false;
        var uv = CurveTaylorSpan.ReadLiftParameters(parameterCurve, interval);
        var spatial = CurveTaylorSpan.ReadLiftCurve(spatialCurve, interval, origin);
        var i = 0;
        var j = 0;
        var covered = interval.Min;
        var bound = 0d;
        var parts = 0;
        if (!CertifyEndpoint(interval.Min) || !CertifyEndpoint(interval.Max))
            return false;
        while (i < uv.Length && j < spatial.Length)
        {
            var a = uv[i];
            var b = spatial[j];
            var lower = Math.Max(interval.Min, Math.Max(a.Domain.Min, b.Domain.Min));
            var upper = Math.Min(interval.Max, Math.Min(a.Domain.Max, b.Domain.Max));
            if (lower < upper)
            {
                if (lower != covered || !Certify(a, b, lower, upper, 0))
                    return false;
                covered = upper;
            }
            if (a.Domain.Max <= b.Domain.Max)
                i++;
            if (b.Domain.Max <= a.Domain.Max)
                j++;
        }
        if (covered != interval.Max)
            return false;
        certifiedDeviation = bound;
        return true;

        bool CertifyEndpoint(double parameter)
        {
            // A spline endpoint uses the right span when the next piece is in its
            // domain. A polar elliptical arc can retain a separate authored endpoint.
            var parameters = Array.FindLast(uv, span => span.Domain.Contains(parameter));
            var curve = Array.FindLast(spatial, span => span.Domain.Contains(parameter));
            if (parameters is null || curve is null ||
                !ReadEndpoint(parameters, parameter, out var uvEnd) ||
                !ReadEndpoint(curve, parameter, out var curveEnd) ||
                !box.TryRead(uvEnd, out var offsetEnd, out _, out _, out _, readJumps: false))
                return false;
            var error = Length(offsetEnd.Read(0) - curveEnd.Read(0)).High;
            if (!(error <= maximumDeviation))
                return false;
            bound = Math.Max(bound, error);
            return true;
        }

        static bool ReadEndpoint(CurveTaylorSpan span, double parameter, out IntervalTaylorVector value) =>
            span.TryReadAuthoredEnd(parameter, out value) || span.TryRead(parameter, parameter, out value);

        bool Certify(CurveTaylorSpan parameters, CurveTaylorSpan curve, double lower, double upper, int depth)
        {
            var middle = lower + (upper - lower) * .5;
            if (parameters.TryRead(middle, middle, out var uvMid) && curve.TryRead(middle, middle, out var curveMid) &&
                box.TryRead(uvMid, out var offsetMid, out _, out _, out _, readJumps: false))
            {
                var atMiddle = offsetMid.Read(0) - curveMid.Read(0);
                if (Length(atMiddle).Low > maximumDeviation)
                    return false;
                if (parameters.TryRead(lower, upper, out var uvRange) && curve.TryRead(lower, upper, out var curveRange) &&
                    box.TryRead(uvRange, out var offsetRange, out var singleCell, out var clamped, out var jumps))
                {
                    var direct = Length((offsetRange - curveRange).Read(0)).High;
                    var error = direct;
                    if (!clamped)
                    {
                        var dt = Interval.Outward(lower - middle, upper - middle);
                        if (singleCell)
                        {
                            var tangent = (offsetMid - curveMid).Read(1);
                            var second = (offsetRange - curveRange).Read(2);
                            error = Math.Min(error, Length(atMiddle + tangent * dt + second * dt.Square()).High);
                        }
                        else if (jumps is { } jump)
                        {
                            var tangent = (offsetRange - curveRange).Read(1);
                            error = Math.Min(error, Length(atMiddle + tangent * dt + jump).High);
                        }
                    }
                    if (error <= maximumDeviation)
                    {
                        bound = Math.Max(bound, error);
                        return ++parts <= LiftMaxParts;
                    }
                }
            }
            return depth < LiftMaxDepth && lower < middle && middle < upper &&
                Certify(parameters, curve, lower, middle, depth + 1) && Certify(parameters, curve, middle, upper, depth + 1);
        }

        static Interval Length(Vector value) => Vector.SquareRoot(value.SquaredLength);
    }
}
