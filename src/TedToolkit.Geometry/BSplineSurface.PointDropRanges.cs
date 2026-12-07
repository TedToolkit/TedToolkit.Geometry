namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class DropPatch
    {
        public (bool U, bool V) GetIndependentDistanceAxes()
        {
            var constantU = IsConstantAlong(alongU: true);
            var constantV = IsConstantAlong(alongU: false);
            if (constantU && constantV)
                return (true, true);
            var possibleU = !constantU;
            var possibleV = !constantV;
            foreach (var (u, v) in DistanceSamples)
            {
                var jet = Evaluate(u, v);
                possibleU &= IsStationary(jet.Point, jet.U);
                possibleV &= IsStationary(jet.Point, jet.V);
                if (!possibleU && !possibleV)
                    return (constantU, constantV);
            }

            // Squared distance is Q/R, with Bernstein polynomials Q = A·A and R = W².
            // It is independent of an axis when each of its coefficient slices has the
            // same quotient as the first slice. Verify the cross products in Bernstein form.
            var squares = SquareControlNet();
            return (constantU || possibleU && HasCommonRatio(squares, 2 * degreeU, 2 * degreeV, alongU: true),
                constantV || possibleV && HasCommonRatio(squares, 2 * degreeU, 2 * degreeV, alongU: false));

            static bool IsStationary(Vector3d point, Vector3d tangent) =>
                Math.Abs(point.Dot(tangent)) <= 128 * DropRoundoff * point.Length * tangent.Length;
        }

        private static readonly (double U, double V)[] DistanceSamples = [(.25, .25), (.5, .5), (.75, .25), (.25, .75)];

        private readonly record struct DistanceControl(double Numerator, double Denominator);

        private DistanceControl[] SquareControlNet()
        {
            var degree2U = 2 * degreeU;
            var degree2V = 2 * degreeV;
            var result = new DistanceControl[checked((degree2U + 1) * (degree2V + 1))];
            var weightsU = new double[degreeU + 1];
            var weightsV = new double[degreeV + 1];
            for (var u = 0; u <= degree2U; u++)
            {
                var firstU = SplineControlNet.FillProductWeights(degreeU, degreeU, u, weightsU, out var countU);
                for (var v = 0; v <= degree2V; v++)
                {
                    var firstV = SplineControlNet.FillProductWeights(degreeV, degreeV, v, weightsV, out var countV);
                    double numerator = 0, denominator = 0;
                    for (var i = firstU; i < firstU + countU; i++)
                        for (var j = firstV; j < firstV + countV; j++)
                        {
                            var a = controls[i * CountV + j];
                            var b = controls[(u - i) * CountV + v - j];
                            var blend = weightsU[i - firstU] * weightsV[j - firstV];
                            numerator += blend * a.Numerator.Dot(b.Numerator);
                            denominator += blend * a.Weight * b.Weight;
                        }
                    result[u * (degree2V + 1) + v] = new(numerator, denominator);
                }
            }
            return result;
        }

        private static bool HasCommonRatio(DistanceControl[] coefficients, int degreeU, int degreeV, bool alongU)
        {
            var width = degreeV + 1;
            var lines = alongU ? degreeU : degreeV;
            var degree = alongU ? degreeV : degreeU;
            var stride = alongU ? 1 : width;
            var lineStride = alongU ? width : 1;
            var weights = new double[degree + 1];
            for (var k = 0; k <= 2 * degree; k++)
            {
                var first = SplineControlNet.FillProductWeights(degree, degree, k, weights, out var count);
                for (var line = 1; line <= lines; line++)
                {
                    double difference = 0, magnitude = 0;
                    var start = line * lineStride;
                    for (var j = first; j < first + count; j++)
                    {
                        var a = coefficients[start + j * stride];
                        var b = coefficients[(k - j) * stride];
                        if (!(a.Denominator > 0 && b.Denominator > 0))
                            return false;
                        var firstProduct = a.Numerator * b.Denominator;
                        var secondProduct = a.Denominator * b.Numerator;
                        difference += weights[j - first] * (firstProduct - secondProduct);
                        magnitude += weights[j - first] * (Math.Abs(firstProduct) + Math.Abs(secondProduct));
                    }
                    if (Math.Abs(difference) > 128 * DropRoundoff * magnitude)
                        return false;
                }
            }
            return true;
        }
    }
}
