// Adapts the implicit Bernstein containment test in SolidCore's surface/implicit.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal bool LiesOnAnalyticSupport(ISurface3d support) => support switch
    {
        CylinderSurface3d cylinder => CertifySupport(cylinder.Frame, cylinder.Radius, 0, 0, sphere: false),
        ConeSurface3d cone => LiesOnCone(cone.Frame, cone.RadiusAtOrigin, cone.Slope),
        SphereSurface3d sphere => CertifySupport(sphere.Frame, sphere.Radius, 0, 0, sphere: true),
        TorusSurface3d torus => CertifySupport(torus.Frame, torus.MajorRadius, 0, torus.MinorRadius, sphere: false),
        // Use the sphere equation directly when the torus quartic becomes its square.
        ToroidalSurface3d { MajorRadius: 0 } torus => CertifySupport(torus.Frame, torus.MinorRadius, 0, 0, sphere: true),
        // The implicit point set uses the magnitude of the major radius. The chart still uses its sign.
        ToroidalSurface3d torus => CertifySupport(torus.Frame, Math.Abs(torus.MajorRadius), 0, torus.MinorRadius, sphere: false),
        _ => false,
    };

    internal bool LiesOnCone(Frame3d frame, double radius, double slope, bool refineNappe = true) =>
        CertifySupport(frame, radius, slope, 0, sphere: false, refineConeNappe: refineNappe);

    internal bool LiesOnBall(BallPatchLabel ball, double relativeTolerance) =>
        _weights.Length != 0 && CertifySupport(Frame3d.Identity.Translate(ball.Center.OffsetFrom(default)),
            ball.Radius, 0, 0, sphere: true, relativeTolerance);

    private bool CertifySupport(Frame3d frame, double radius, double slope, double minorRadius, bool sphere,
        double relativeTolerance = 0, bool refineConeNappe = true)
    {
        var scale = Math.Max(radius, minorRadius);
        foreach (var point in _controlPoints)
            scale = Math.Max(scale, point.OffsetFrom(frame.Origin).MaximumMagnitude);
        if (!(scale > 0 && double.IsFinite(scale)))
            return false;
        var scaledRadius = radius / scale;
        var scaledMinor = minorRadius / scale;
        if ((radius > 0 && scaledRadius == 0) || (minorRadius > 0 && scaledMinor == 0))
            return false;
        var originSize = frame.Origin.MaximumMagnitude / scale;
        var axis = frame.ZAxis;
        var uSpans = ReadSpans(_knotsU, DegreeU, new(DomainU.Start, DomainU.End));
        var vSpans = ReadSpans(_knotsV, DegreeV, new(DomainV.Start, DomainV.End));
        var coneRefinementWork = 1_000_000L;
        try
        {
            foreach (var (u, spanU) in uSpans)
                foreach (var (v, spanV) in vSpans)
                {
                    var domain = new Bounds2d(u, v);
                    var patch = CreateDropPatch(domain, spanU, spanV, frame.Origin, scale, null);
                    if (!patch.FitsSupport(axis, scaledRadius, slope, scaledMinor, sphere, originSize, relativeTolerance,
                            out var refineConeRadius) || refineConeRadius && (!refineConeNappe ||
                        !CertifyPositiveConeRadius(domain, spanU, spanV, frame, radius, scale, slope, ref coneRefinementWork)))
                        return false;
                }
        }
        catch (ArithmeticException)
        {
            // Extreme ratios can make the homogeneous span unrepresentable.
            return false;
        }
        return true;
    }

    // SolidCore's hlr/spline.rs refines the signed nappe hull when the control hull
    // straddles the apex plane. Re-extract the original patch with rounded bounds.
    private bool CertifyPositiveConeRadius(Bounds2d domain, int spanU, int spanV, Frame3d frame, double radius,
        double scale, double slope, ref long remainingWork)
    {
        const int maximumDepth = 24;
        var scaledRadius = ((RoundedInterval)radius).TightDivide(scale);
        var axis = new RoundedVector3d(frame.ZAxis);
        var (countU, countV) = (DegreeU + 1, DegreeV + 1);
        var order = Math.Max(countU, countV);
        var cost = (long)countU * countV * order;
        // The span blossom costs another factor of the order compared with a midpoint split.
        if (remainingWork / order < cost)
            return false;
        remainingWork -= cost * order;

        var pending = new Stack<(RoundedSplineControl[] Controls, int Depth)>();
        pending.Push((ExtractSectionControls(this, domain, spanU, spanV, frame.Origin, scale), 0));
        while (pending.TryPop(out var cell))
        {
            remainingWork -= cost;
            if (remainingWork < 0)
                return false;

            var positive = true;
            for (var index = 0; index < cell.Controls.Length; index++)
            {
                var control = cell.Controls[index];
                var signedRadius = scaledRadius.TightMultiply(control.Weight).TightAdd(
                    axis.Dot(new RoundedVector3d(control.X, control.Y, control.Z)).TightMultiply(slope));
                if (!signedRadius.IsFinite)
                    return false;
                if (signedRadius.Low > 0)
                    continue;

                // A corner coefficient evaluates the patch; an interior coefficient is only a bound.
                if (signedRadius.High <= 0 && (index < countV || index >= DegreeU * countV) &&
                    (index % countV == 0 || index % countV == DegreeV))
                    return false;
                positive = false;
            }
            if (positive)
                continue;
            if (cell.Depth == maximumDepth || remainingWork < 2 * cost)
                return false;

            var (lower, upper) = BisectControlGrid(cell.Controls, DegreeU, DegreeV, alongU: (cell.Depth & 1) != 0);
            pending.Push((upper, cell.Depth + 1));
            pending.Push((lower, cell.Depth + 1));
        }
        return true;
    }

    private sealed partial class DropPatch
    {
        public bool FitsSupport(Vector3d axis, double radius, double slope, double minorRadius, bool sphere, double originSize,
            double relativeTolerance, out bool refineConeRadius)
        {
            refineConeRadius = false;
            var x = new double[controls.Length];
            var y = new double[controls.Length];
            var z = new double[controls.Length];
            var w = new double[controls.Length];
            var a = new double[controls.Length];
            var size = 0d;
            var maxWeight = 0d;
            for (var i = 0; i < controls.Length; i++)
            {
                var numerator = controls[i].Numerator;
                x[i] = numerator.X;
                y[i] = numerator.Y;
                z[i] = numerator.Z;
                w[i] = controls[i].Weight;
                a[i] = axis.Dot(numerator);
                size = Math.Max(size, numerator.MaximumMagnitude);
                maxWeight = Math.Max(maxWeight, w[i]);
            }

            // Clear the rational denominator and test every tensor Bernstein coefficient.
            var weight = new SupportPolynomial(degreeU, degreeV, w);
            var axial = new SupportPolynomial(degreeU, degreeV, a);
            var normSquared = new SupportPolynomial(degreeU, degreeV, x).Square()
                .AddScaled(new SupportPolynomial(degreeU, degreeV, y).Square(), 1)
                .AddScaled(new SupportPolynomial(degreeU, degreeV, z).Square(), 1);
            var absolute = size + 2 * originSize * maxWeight;
            var error = (4d * (minorRadius > 0 ? 4 : 2) * controls.Length + 16) * 1.1102230246251565e-16;
            error /= 1 - error;

            SupportPolynomial residual;
            double scale;
            if (sphere)
            {
                residual = normSquared.AddScaled(weight.Square(), -radius * radius);
                scale = (size + radius * maxWeight) * (absolute + radius * maxWeight);
            }
            else if (minorRadius > 0)
            {
                var weightSquared = weight.Square();
                var radialSquared = normSquared.AddScaled(axial.Square(), -1);
                residual = normSquared.AddScaled(weightSquared, (radius + minorRadius) * (radius - minorRadius)).Square()
                    .AddScaled(radialSquared.Multiply(weightSquared), -4 * radius * radius);
                var extent = (radius + minorRadius) * maxWeight;
                var shifted = size + extent;
                scale = shifted * shifted * shifted * (absolute + extent);
            }
            else
            {
                var coneRadius = weight.Scale(radius).AddScaled(axial, slope);
                var slopeSize = Math.Abs(slope);
                var branchError = error * (radius * maxWeight + slopeSize * absolute);
                // The squared cone equation alone cannot certify either nappe.
                refineConeRadius = slope != 0 && !coneRadius.Coefficients.All(coefficient => coefficient >= -branchError);
                residual = normSquared.AddScaled(axial.Square(), -1).AddScaled(coneRadius.Square(), -1);
                scale = (size + (radius + slopeSize * size) * maxWeight) *
                    (absolute + (radius + slopeSize * absolute) * maxWeight);
            }

            var tolerance = scale * error;
            if (sphere && relativeTolerance != 0)
            {
                var sphereScale = radius * maxWeight;
                tolerance += relativeTolerance * sphereScale * sphereScale;
            }
            return tolerance >= 0 && double.IsFinite(tolerance) &&
                residual.Coefficients.All(coefficient => Math.Abs(coefficient) <= tolerance);
        }
    }

    private sealed class SupportPolynomial(int degreeU, int degreeV, double[] coefficients)
    {
        private int DegreeU => degreeU;
        private int DegreeV => degreeV;
        public double[] Coefficients => coefficients;

        public SupportPolynomial Square() => Multiply(this);

        public SupportPolynomial Scale(double factor) => new(degreeU, degreeV, Array.ConvertAll(coefficients, value => value * factor));

        public SupportPolynomial AddScaled(SupportPolynomial other, double factor)
        {
            var result = new double[coefficients.Length];
            for (var i = 0; i < result.Length; i++)
                result[i] = coefficients[i] + factor * other.Coefficients[i];
            return new(degreeU, degreeV, result);
        }

        public SupportPolynomial Multiply(SupportPolynomial other)
        {
            var resultU = checked(degreeU + other.DegreeU);
            var resultV = checked(degreeV + other.DegreeV);
            var product = new double[checked((resultU + 1) * (resultV + 1))];
            var weightsU = new double[degreeU + 1];
            var weightsV = new double[degreeV + 1];
            for (var u = 0; u <= resultU; u++)
            {
                var firstU = SplineControlNet.FillProductWeights(degreeU, other.DegreeU, u, weightsU, out var countU);
                for (var v = 0; v <= resultV; v++)
                {
                    var firstV = SplineControlNet.FillProductWeights(degreeV, other.DegreeV, v, weightsV, out var countV);
                    var sum = 0d;
                    for (var i = 0; i < countU; i++)
                        for (var j = 0; j < countV; j++)
                        {
                            var leftU = firstU + i;
                            var leftV = firstV + j;
                            sum += weightsU[i] * weightsV[j] * coefficients[leftU * (degreeV + 1) + leftV] *
                                other.Coefficients[(u - leftU) * (other.DegreeV + 1) + v - leftV];
                        }
                    product[u * (resultV + 1) + v] = sum;
                }
            }
            return new(resultU, resultV, product);
        }
    }
}
