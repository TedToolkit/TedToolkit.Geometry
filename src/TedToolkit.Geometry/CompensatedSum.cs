namespace TedToolkit.Geometry;

// Tracks the rounding residual when summing contributions of different magnitudes.
internal struct CompensatedSum
{
    private double _sum;
    private double _correction;

    internal readonly double Value => _sum + _correction;

    internal void Add(double value)
    {
        var next = _sum + value;
        if (double.IsFinite(next))
            _correction += Math.Abs(_sum) >= Math.Abs(value) ? (_sum - next) + value : (value - next) + _sum;
        _sum = next;
    }
}
