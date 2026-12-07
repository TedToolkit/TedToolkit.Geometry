namespace TedToolkit.Geometry.Tess;

// Reuses basis values in V and contracts the local rows in U before evaluating the samples.
internal sealed class SplineGridRows
{
    private readonly BSplineSurface _surface;
    private readonly int[] _starts;
    private readonly double[] _basisV;
    private readonly double[] _basisU;
    private readonly double _weightScale;
    private readonly Vector3d[] _numerators;
    private readonly double[] _denominators;
    private readonly int _first;

    internal SplineGridRows(BSplineSurface surface, double[] sites)
    {
        _surface = surface;
        var sizeV = surface.DegreeV + 1;
        _starts = new int[sites.Length];
        _basisV = new double[checked(sizeV * sites.Length)];
        _basisU = new double[surface.DegreeU + 1];
        for (var i = 0; i < sites.Length; i++)
            _starts[i] = SplineBasis.Evaluate(surface.KnotsV, sites[i], _basisV.AsSpan(i * sizeV, sizeV), []);
        _first = _starts[0];
        var width = _starts[^1] + sizeV - _first;
        _numerators = new Vector3d[width];
        _denominators = new double[width];
        _weightScale = 1;
        if (!surface.Weights.IsEmpty)
        {
            var scale = 0d;
            foreach (var weight in surface.Weights)
                scale = Math.Max(scale, weight);
            _weightScale = scale;
        }
    }

    internal void Evaluate(double u, Span<Point3d> row, ReadOnlySpan<bool> wanted = default)
    {
        Array.Clear(_numerators);
        Array.Clear(_denominators);
        var firstU = SplineBasis.Evaluate(_surface.KnotsU, u, _basisU, []);
        var controls = _surface.ControlPoints;
        var weights = _surface.Weights;
        var sizeV = _surface.DegreeV + 1;
        for (var i = 0; i < _basisU.Length; i++)
        {
            var factor = _basisU[i];
            if (factor == 0)
                continue;
            var start = (firstU + i) * _surface.ControlPointCountV + _first;
            for (var j = 0; j < _numerators.Length; j++)
            {
                var coefficient = weights.IsEmpty ? factor : factor * (weights[start + j] / _weightScale);
                _numerators[j] = _numerators[j].Add(controls[start + j].OffsetFrom(default).Scale(coefficient));
                _denominators[j] += coefficient;
            }
        }
        for (var i = 0; i < _starts.Length; i++)
        {
            if (!wanted.IsEmpty && !wanted[i])
                continue;
            var start = _starts[i] - _first;
            var basis = _basisV.AsSpan(i * sizeV, sizeV);
            var numerator = default(Vector3d);
            var denominator = 0d;
            for (var j = 0; j < sizeV; j++)
            {
                numerator = numerator.Add(_numerators[start + j].Scale(basis[j]));
                denominator += _denominators[start + j] * basis[j];
            }
            var point = numerator.Divide(denominator).AsPoint();
            row[i] = denominator < 1e-200 || !point.IsFinite ? EvaluateLocal(firstU, i, basis) : point;
        }
    }

    private Point3d EvaluateLocal(int firstU, int sample, ReadOnlySpan<double> basisV)
    {
        // When the globally scaled weights underflow, scale only the active products.
        var sizeV = basisV.Length;
        var count = checked(_basisU.Length * sizeV);
        Span<(double Mantissa, int Exponent)> terms = count <= 128
            ? stackalloc (double, int)[count] : new (double, int)[count];
        terms.Clear();
        var weights = _surface.Weights;
        var controls = _surface.ControlPoints;
        var largestExponent = int.MinValue;
        var stride = _surface.ControlPointCountV;
        var first = firstU * stride + _starts[sample];
        for (var i = 0; i < _basisU.Length; i++)
            for (var j = 0; j < sizeV; j++)
            {
                var u = _basisU[i];
                var v = basisV[j];
                if (u == 0 || v == 0)
                    continue;
                var weight = weights.IsEmpty ? 1 : weights[first + i * stride + j];
                var eu = Math.ILogB(u);
                var ev = Math.ILogB(v);
                var ew = Math.ILogB(weight);
                var exponent = eu + ev + ew;
                terms[i * sizeV + j] = (Math.ScaleB(u, -eu) * Math.ScaleB(v, -ev) * Math.ScaleB(weight, -ew), exponent);
                largestExponent = Math.Max(largestExponent, exponent);
            }
        var denominator = 0d;
        foreach (ref var term in terms)
            if (term.Mantissa != 0)
            {
                term.Mantissa = Math.ScaleB(term.Mantissa, term.Exponent - largestExponent);
                denominator += term.Mantissa;
            }
        if (!(denominator > 0))
            throw new ArithmeticException("A mesh grid sample has no finite rational denominator.");
        var numerator = default(Vector3d);
        for (var i = 0; i < _basisU.Length; i++)
            for (var j = 0; j < sizeV; j++)
                numerator = numerator.Add(controls[first + i * stride + j].OffsetFrom(default)
                    .Scale(terms[i * sizeV + j].Mantissa / denominator));
        return numerator.IsFinite ? numerator.AsPoint() : throw new ArithmeticException("A mesh grid sample exceeds the finite range.");
    }
}
