// Adapts closed_within in SolidCore's solidcore-step/src/topology.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal BSplineSurface RepairPeriodicBoundary(double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            return this;

        var lastU = (ControlPointCountU - 1) * _countV;
        var lastV = _countV - 1;
        var rangeU = DomainU;
        var rangeV = DomainV;
        var u = _knotsU[0] == rangeU.Start && _knotsU[^1] == rangeU.End &&
            CanClose(lastU, ControlPointCountU / 2 * _countV, 1, _countV);
        var v = _knotsV[0] == rangeV.Start && _knotsV[^1] == rangeV.End &&
            CanClose(lastV, _countV / 2, _countV, ControlPointCountU);
        if (u == v)
            return this;

        var closed = SplineClosure.GetClosedAxes(this);
        if (u ? closed.U : closed.V)
            return this;

        var points = _controlPoints.ToArray();
        var weights = _weights.ToArray();
        var opposite = u ? lastU : lastV;
        var stride = u ? 1 : _countV;
        var pairs = u ? _countV : ControlPointCountU;
        for (var i = 0; i < pairs; i++)
        {
            var first = i * stride;
            var last = first + opposite;
            if (weights.Length == 0)
                points[first] = points[last] = points[first].Midpoint(points[last]);
            else
            {
                // Average in homogeneous space without multiplying a translated point by its weight.
                var a = weights[first];
                var b = weights[last];
                var scale = Math.Max(a, b);
                var lastFraction = (b / scale) / (a / scale + b / scale);
                points[first] = points[last] = points[first].Along(points[last].OffsetFrom(points[first]), lastFraction);
                weights[first] = weights[last] = Math.Min(a, b) + Math.Abs(a - b) / 2;
            }
        }
        return CreateUnclamped(DegreeU, DegreeV, points, KnotsU, KnotsV, weights);

        bool CanClose(int opposite, int middle, int stride, int count)
        {
            var gap = 0d;
            var width = 0d;
            var weightGap = 0d;
            for (var i = 0; i < count; i++)
            {
                var first = i * stride;
                var last = first + opposite;
                var point = _controlPoints[first];
                gap = Math.Max(gap, _controlPoints[last].OffsetFrom(point).Length);
                if (gap > tolerance)
                    return false;
                width = Math.Max(width, _controlPoints[first + middle].OffsetFrom(point).Length);
                if (_weights.Length > 0)
                    weightGap = Math.Max(weightGap, Math.Abs(_weights[first] - _weights[last]));
            }
            if (!(gap > 0 && width > 10 * tolerance))
                return false;
            if (weightGap == 0)
                return true;

            var bounds = new Bounds3d(_controlPoints[0]);
            var leastWeight = double.PositiveInfinity;
            for (var i = 0; i < _controlPoints.Length; i++)
            {
                bounds = bounds.Include(_controlPoints[i]);
                leastWeight = Math.Min(leastWeight, _weights[i]);
            }
            var diameter = bounds.Size.Length;
            if (!double.IsFinite(diameter))
                return false;
            // The rational displacement is bounded by half the positional gap plus the
            // weight change times the control-net diameter divided by its least weight.
            var weightMovement = ScaledNumber.From(weightGap)
                .Divide(ScaledNumber.From(leastWeight))
                .Multiply(ScaledNumber.From(diameter))
                .Multiply(ScaledNumber.From(.5));
            return weightMovement.MagnitudeWithin(ScaledNumber.From(tolerance - gap / 2));
        }
    }
}
