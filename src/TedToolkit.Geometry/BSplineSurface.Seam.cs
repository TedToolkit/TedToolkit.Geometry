// Adapts restarted in solidcore-step/src/assembly/seams.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal BSplineSurface? MoveClosedUSeam(double start)
    {
        var (first, last) = DomainU;
        if (!(first < start && start < last) || DegreeU == 0 || !SplineClosure.GetClosedAxes(this).U)
            return null;

        // Scaling individual U curves to join differing end weights would change
        // blending in V. The curve editor verifies endpoint coordinates within rounding.
        var opposite = (ControlPointCountU - 1) * _countV;
        if (_weights.Length != 0 && !_weights.AsSpan(0, _countV).SequenceEqual(_weights.AsSpan(opposite, _countV)))
            return null;
        try
        {
            return EditControlLines(alongU: true, line => (line.MoveSeam(start), null)).First;
        }
        catch (Exception exception) when (exception is ArithmeticException or InvalidOperationException)
        {
            return null;
        }
    }
}
