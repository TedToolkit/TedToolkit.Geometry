namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class CylinderPairTrace
    {
        private void AddHeightCuts(ParameterInterval heights, double center, double ringRadius,
            double targetRadius, double offset, double tilt, bool isFirst)
        {
            Add(heights.Min);
            Add(heights.Max);

            void Add(double height)
            {
                var shift = tilt * (height - center);
                var minor = cosine * ringRadius;
                if (Math.Abs(shift) - Math.Abs(minor) > targetRadius)
                    return;
                // Project the fixed-height ring into the other cylinder's
                // transverse plane, and intersect the ellipse with its circle.
                foreach (var root in CircleQuadricAngles(new(offset, shift, targetRadius),
                    new(ringRadius, 0, 0), new(0, minor, 0)))
                {
                    var angle = root;
                    if (!isFirst)
                    {
                        var (sin, cos) = Math.SinCos(angle);
                        angle = Math.Atan2(Math.FusedMultiplyAdd(minor, sin, shift),
                            Math.FusedMultiplyAdd(ringRadius, cos, offset));
                    }
                    _heights.Add(new(NormalizeSectionAngle(angle - firstPhase), false));
                }
            }
        }
    }
}
