using System.Runtime.Intrinsics;

namespace TedToolkit.Geometry.Tess;

// Adapts nurbs-grid-mesh/src/surface.rs::NurbsSurface::new and trim.rs::eval_rows.
internal sealed class SplineGridRows
{
    private readonly BSplineSurface _surface;
    private readonly HomogeneousPoint3d[] _poles;
    private readonly int[] _starts;
    private readonly double[] _basisV;
    private readonly double[] _basisU;
    private readonly double[] _left;
    private readonly double[] _right;
    private readonly HomogeneousPoint3d[] _rows;
    private readonly Vector256<double>[]? _vectorRows;
    private readonly int _first;

    internal SplineGridRows(BSplineSurface surface, double[] sites)
    {
        _surface = surface;
        var controls = surface.ControlPoints;
        var weights = surface.Weights;
        _poles = new HomogeneousPoint3d[controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var (x, y, z) = controls[i];
            if (weights.IsEmpty)
                _poles[i] = new(new(x, y, z), 1);
            else
            {
                var weight = weights[i];
                _poles[i] = new(new(x * weight, y * weight, z * weight), weight);
            }
        }

        var sizeV = surface.DegreeV + 1;
        _starts = new int[sites.Length];
        _basisV = new double[checked(sizeV * sites.Length)];
        _basisU = new double[surface.DegreeU + 1];
        _left = new double[Math.Max(_basisU.Length, sizeV)];
        _right = new double[_left.Length];
        for (var i = 0; i < sites.Length; i++)
            _starts[i] = EvaluateBasis(surface.KnotsV, sites[i], _basisV.AsSpan(i * sizeV, sizeV));
        _first = _starts[0];
        var width = _starts[^1] + sizeV - _first;
        if (Vector256.IsHardwareAccelerated)
        {
            _vectorRows = new Vector256<double>[width];
            _rows = [];
        }
        else
            _rows = new HomogeneousPoint3d[width];
    }

    internal void Evaluate(double u, Span<Point3d> row, ReadOnlySpan<bool> wanted = default)
    {
        var firstU = EvaluateBasis(_surface.KnotsU, u, _basisU);
        if (_vectorRows is not null)
        {
            EvaluateVectorized(firstU, row, wanted, _vectorRows);
            return;
        }

        Array.Clear(_rows);
        var sizeV = _surface.DegreeV + 1;
        for (var i = 0; i < _basisU.Length; i++)
        {
            var factor = _basisU[i];
            var start = (firstU + i) * _surface.ControlPointCountV + _first;
            for (var j = 0; j < _rows.Length; j++)
                _rows[j] = AddScaled(_rows[j], factor, _poles[start + j]);
        }
        for (var i = 0; i < _starts.Length; i++)
        {
            if (!wanted.IsEmpty && !wanted[i])
                continue;
            var start = _starts[i] - _first;
            var basis = _basisV.AsSpan(i * sizeV, sizeV);
            var sum = default(HomogeneousPoint3d);
            for (var j = 0; j < sizeV; j++)
                sum = AddScaled(sum, basis[j], _rows[start + j]);
            row[i] = sum.Numerator.Divide(sum.Weight).AsPoint();
        }
    }

    private void EvaluateVectorized(int firstU, Span<Point3d> row, ReadOnlySpan<bool> wanted, Span<Vector256<double>> rows)
    {
        rows.Clear();
        var sizeV = _surface.DegreeV + 1;
        // Keep separate multiply and add steps, including the zero factors at knot endpoints.
        for (var i = 0; i < _basisU.Length; i++)
        {
            var factor = Vector256.Create(_basisU[i]);
            var start = (firstU + i) * _surface.ControlPointCountV + _first;
            for (var j = 0; j < rows.Length; j++)
            {
                var (numerator, weight) = _poles[start + j];
                rows[j] += factor * Vector256.Create(numerator.X, numerator.Y, numerator.Z, weight);
            }
        }
        for (var i = 0; i < _starts.Length; i++)
        {
            if (!wanted.IsEmpty && !wanted[i])
                continue;
            var start = _starts[i] - _first;
            var basis = _basisV.AsSpan(i * sizeV, sizeV);
            var sum = Vector256<double>.Zero;
            for (var j = 0; j < sizeV; j++)
                sum += Vector256.Create(basis[j]) * rows[start + j];
            var weight = sum.GetElement(3);
            row[i] = new(sum.GetElement(0) / weight, sum.GetElement(1) / weight, sum.GetElement(2) / weight);
        }
    }

    private static HomogeneousPoint3d AddScaled(HomogeneousPoint3d sum, double factor, HomogeneousPoint3d pole) =>
        new(new(sum.Numerator.X + factor * pole.Numerator.X,
                sum.Numerator.Y + factor * pole.Numerator.Y,
                sum.Numerator.Z + factor * pole.Numerator.Z),
            sum.Weight + factor * pole.Weight);

    // The value column of nurbs-grid-mesh/src/surface.rs::basis, retaining its knot difference and division order.
    private int EvaluateBasis(ReadOnlySpan<double> knots, double parameter, Span<double> basis)
    {
        var degree = basis.Length - 1;
        var span = SplineBasis.FindSpan(knots, degree, parameter);
        basis[0] = 1;
        for (var order = 1; order <= degree; order++)
        {
            _left[order] = parameter - knots[span + 1 - order];
            _right[order] = knots[span + order] - parameter;
            var saved = 0d;
            for (var term = 0; term < order; term++)
            {
                var lower = _right[term + 1] + _left[order - term];
                var previous = basis[term] / lower;
                basis[term] = saved + _right[term + 1] * previous;
                saved = _left[order - term] * previous;
            }
            basis[order] = saved;
        }
        return span - degree;
    }
}
