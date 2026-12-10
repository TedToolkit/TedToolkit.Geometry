using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    // Integrates (x/2, y/2, 0) · (S_u × S_v) over the active rectangle, with
    // cyclic cardinal coordinates about the supplied origin. The caller must
    // establish complete, correctly oriented trim coverage of that rectangle.
    internal bool TryIntegrateRepeatedWeightRadialFlux(int axialAxis, Point3d origin, out Interval flux,
        CancellationToken cancellationToken)
    {
        const int maximumCells = 512;
        flux = default;
        if (axialAxis is < 0 or > 2 || !origin.IsFinite || DegreeU is < 1 or > 3 || DegreeV is < 1 or > 2 ||
            !TryReadContinuousClampedSpans(KnotsU, DegreeU, maximumCells, out var spansU) ||
            !TryReadContinuousClampedSpans(KnotsV, DegreeV, maximumCells / spansU.Count, out var spansV))
            return false;

        var points = ControlPoints;
        var weights = Weights;
        var columns = ControlPointCountV;
        for (var i = 0; i < weights.Length; i++)
        {
            var weight = weights[i];
            if (!(weight > 0 && double.IsFinite(weight)) || weight != weights[i % columns])
                return false;
        }

        var xAxis = (axialAxis + 1) % 3;
        var yAxis = (axialAxis + 2) % 3;
        var projected = new RoundedSplineControl[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var weight = weights.IsEmpty ? 1 : weights[i];
            projected[i] = new(ReadCoordinate(points[i], xAxis).TightMultiply(weight),
                ReadCoordinate(points[i], yAxis).TightMultiply(weight),
                ReadCoordinate(points[i], axialAxis).TightMultiply(weight), weight);
        }

        var countU = DegreeU + 1;
        var countV = DegreeV + 1;
        Interval total = default;
        foreach (var spanU in spansU)
        foreach (var spanV in spansV)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var firstU = spanU - DegreeU;
            var firstV = spanV - DegreeV;
            var net = new RoundedSplineControl[countU * countV];
            for (var i = 0; i < countU; i++)
                projected.AsSpan((firstU + i) * columns + firstV, countV).CopyTo(net.AsSpan(i * countV, countV));
            if (spansU.Count != 1)
                net = ExtractAxis(net, countU, countV, firstU, KnotsU, KnotsU[spanU], KnotsU[spanU + 1], alongU: true);
            if (spansV.Count != 1)
                net = ExtractAxis(net, countU, countV, firstV, KnotsV, KnotsV[spanV], KnotsV[spanV + 1], alongU: false);
            if (!TryIntegrateRepeatedWeightCell(net, DegreeU, DegreeV, out var cell))
                return false;
            total = total.TightAdd(cell);
        }

        flux = total;
        return flux.IsFinite;

        Interval ReadCoordinate(Point3d point, int axis) =>
            ((Interval)Coordinate(point, axis)).TightSubtract(Coordinate(origin, axis));

        static double Coordinate(Point3d point, int axis) => axis switch { 0 => point.X, 1 => point.Y, _ => point.Z };
    }

    private static bool TryReadContinuousClampedSpans(ReadOnlySpan<double> knots, int degree, int maximum,
        out List<int> spans)
    {
        spans = [];
        var last = knots.Length - degree - 1;
        if (knots[0] != knots[degree] || knots[last] != knots[^1] || knots[degree + 1] == knots[degree] ||
            knots[last - 1] == knots[last])
            return false;
        for (var i = degree; i < last; i++)
        {
            if (!(knots[i] < knots[i + 1]))
                continue;
            if (spans.Count == maximum || spans.Count > 0 && i - spans[^1] > degree)
                return false;
            spans.Add(i);
        }
        return spans.Count > 0;
    }

    private static bool TryIntegrateRepeatedWeightCell(RoundedSplineControl[] controls, int u, int v, out Interval flux)
    {
        flux = default;
        var (x, y, z) = OffsetPolynomialPatch.Read(controls, u, v, rational: false).Numerator;
        var weight = new OffsetPolynomial(0, v,
            Array.ConvertAll(controls[..(v + 1)], c => new Coefficient(c.Weight)));
        if (!weight.Bounds.IsFinite || !(weight.Bounds.Low > 0))
            return false;

        // Write S = (x,y,z)/w. The exactly repeated angular weights imply w_u = 0.
        // Keep the full z_v term for represented rows whose axial controls differ.
        var crossU = x.Multiply(y.Differentiate(alongU: true)).Add(y.Multiply(x.Differentiate(alongU: true)), -1);
        var crossV = y.Multiply(x.Differentiate(alongU: false)).Add(x.Multiply(y.Differentiate(alongU: false)), -1);
        var axialV = z.Differentiate(alongU: false).Multiply(weight).Add(z.Multiply(weight.Differentiate(alongU: false)), -1);
        var numerator = crossU.Multiply(axialV).Add(z.Differentiate(alongU: true).Multiply(crossV).Multiply(weight), 1);
        var square = weight.Multiply(weight);
        // Cell derivatives use normalized Bézier coordinates, so their area
        // element already includes the change of both knot-span coordinates.
        return numerator.TryIntegrateAngularQuotient(square.Multiply(square).Scale(2), out flux);
    }

    private sealed partial class OffsetPolynomial
    {
        internal bool TryIntegrateAngularQuotient(OffsetPolynomial denominator, out Interval integral)
        {
            var average = new Coefficient[DegreeV + 1];
            var source = Coefficients;
            for (var j = 0; j <= DegreeV; j++)
            {
                Interval sum = default;
                for (var i = 0; i <= DegreeU; i++)
                    sum = sum.TightAdd(source[i * (DegreeV + 1) + j].Value);
                // Every degree-n Bernstein basis term has integral 1/(n+1).
                average[j] = new(sum.TightDivide(DegreeU + 1));
            }

            var numerator = new OffsetPolynomial(0, DegreeV, average).Elevate(0, denominator.DegreeV);
            integral = Integrate(numerator, denominator, 6);
            return integral.IsFinite;

            static Interval Integrate(OffsetPolynomial n, OffsetPolynomial d, int depth)
            {
                if (depth != 0)
                {
                    var (n0, n1) = n.Split(alongU: false);
                    var (dBefore, dAfter) = d.Split(alongU: false);
                    return Integrate(n0, dBefore, depth - 1).TightAdd(Integrate(n1, dAfter, depth - 1)).TightMultiply(.5);
                }

                var nc = n.Coefficients;
                var dc = d.Coefficients;
                var dRange = d.Bounds;
                if (!(dRange.Low > 0 && dRange.IsFinite))
                    return new(double.NegativeInfinity, double.PositiveInfinity);
                var quotient = nc[0].Value.TightDivide(dc[0].Value);
                for (var i = 1; i < nc.Length; i++)
                    quotient = quotient.Hull(nc[i].Value.TightDivide(dc[i].Value));
                if (!quotient.IsFinite)
                    return quotient;

                // Positive weights put the integral inside the quotient-control hull.
                // Integrate the residual's polynomial mean before bounding its
                // product with the remaining variation in the inverse denominator.
                var center = double.Lerp(quotient.Low, quotient.High, .5);
                var d0 = double.Lerp(dRange.Low, dRange.High, .5);
                Interval residualRange = default, residualSum = default;
                for (var i = 0; i < nc.Length; i++)
                {
                    var residual = nc[i].Value.TightSubtract(dc[i].Value.TightMultiply(center));
                    residualRange = i == 0 ? residual : residualRange.Hull(residual);
                    residualSum = residualSum.TightAdd(residual);
                }
                var inverseDifference = ((Interval)d0).TightSubtract(dRange).TightDivide(dRange.TightMultiply(d0));
                var enclosure = ((Interval)center).TightAdd(residualSum.TightDivide(nc.Length).TightDivide(d0))
                    .TightAdd(residualRange.TightMultiply(inverseDifference));
                if (!enclosure.IsFinite)
                    return quotient;
                var lower = Math.Max(enclosure.Low, quotient.Low);
                var upper = Math.Min(enclosure.High, quotient.High);
                return lower <= upper ? new(lower, upper) : quotient;
            }
        }
    }
}
