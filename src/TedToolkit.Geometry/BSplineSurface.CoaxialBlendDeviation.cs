// Adapts the rational form comparison in SolidCore's blend/fillet_section/recertify.rs. See NOTICE.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private bool CertifyCoaxialBlend(CoaxialHighOrderRoundChart chart, double tolerance)
    {
        const int sectionDegree = 7;
        const int sectionCount = sectionDegree + 1;
        var leader = chart.LeaderForm;
        var bounds = ActiveSurfaceBounds;
        if (DegreeU != leader.Degree || !KnotsU.SequenceEqual(leader.Knots) ||
            bounds.U != new ParameterInterval(leader.DomainStart, leader.DomainEnd) ||
            DegreeV != sectionDegree || ControlPointCountV != sectionCount ||
            bounds.V != new ParameterInterval(0, 1) || Weights.IsEmpty)
            return false;
        for (var j = 0; j < sectionCount; j++)
            if (KnotsV[j] != 0 || KnotsV[j + sectionCount] != 1)
                return false;

        Span<HomogeneousTaylorControl> section = stackalloc HomogeneousTaylorControl[sectionCount];
        if (!chart.TryReadSectionControls(section))
            return false;

        var firstFormWeight = (Interval)Weights[0];
        var firstBranchWeight = section[0].Weight[0] * leader.ControlPoints[0].Weight;
        if (!(firstFormWeight.Low > 0 && firstBranchWeight.Low > 0 && firstBranchWeight.IsFinite))
            return false;

        var center = new RoundedVector3d(chart.LeaderCircle.Center);
        var axis = new RoundedVector3d(chart.Axis);
        var radius = (Interval)chart.LeaderCircle.Radius;
        var maxPositionGap = 0d;
        var maxWeightGap = 0d;
        var minFormWeight = double.PositiveInfinity;
        var maxBranchRadius = 0d;
        for (var i = 0; i < ControlPointCountU; i++)
        {
            var control = leader.ControlPoints[i];
            if (!(control.Weight > 0))
                return false;
            // Enclose the homogeneous projection instead of rounding it to a Cartesian point first.
            var fromCenter = new RoundedVector3d(control.Numerator) / control.Weight - center;
            var radial = (fromCenter - axis * fromCenter.Dot(axis)) / radius;
            for (var j = 0; j < sectionCount; j++)
            {
                var meridian = section[j];
                var sectionWeight = meridian.Weight[0];
                if (!(sectionWeight.Low > 0 && sectionWeight.IsFinite))
                    return false;
                var branch = (radial * meridian.Point.X[0] + axis * meridian.Point.Z[0]) / sectionWeight;
                var index = i * sectionCount + j;
                var form = new RoundedVector3d(ControlPoints[index]) - center;
                // Scaling all weights of either net by one positive constant preserves its surface.
                var formWeight = (Interval)Weights[index] / firstFormWeight;
                var branchWeight = sectionWeight * control.Weight / firstBranchWeight;
                if (!(formWeight.Low > 0 && branchWeight.Low > 0 && formWeight.IsFinite && branchWeight.IsFinite))
                    return false;

                maxPositionGap = Math.Max(maxPositionGap, (form - branch).ScaledLength().High);
                maxWeightGap = Math.Max(maxWeightGap, (formWeight - branchWeight).Magnitude);
                minFormWeight = Math.Min(minFormWeight, formWeight.Low);
                maxBranchRadius = Math.Max(maxBranchRadius, branch.ScaledLength().High);
            }
        }

        // On the common nonnegative basis N, write the difference of the form F and branch G as
        // sum(N*w*(P-Q) + N*(w-v)*(Q-G))/sum(N*w). Each Q-G lies within the branch hull diameter.
        var diameter = ((Interval)maxBranchRadius).TightMultiply(2);
        var correction = diameter.TightMultiply(maxWeightGap).TightDivide(minFormWeight);
        return ((Interval)maxPositionGap).TightAdd(correction).High <= tolerance;
    }
}
