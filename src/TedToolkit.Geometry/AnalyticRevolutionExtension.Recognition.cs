// Adapts the rational circular-generator and rotation checks in SolidCore's surface/offset_surface.rs.

namespace TedToolkit.Geometry;

internal sealed partial record AnalyticRevolutionExtension
{
    internal static AnalyticRevolutionExtension? Recognize(BSplineSurface surface) =>
        surface.Weights.IsEmpty ? null : ReadChart(surface, true) ?? ReadChart(surface, false);

    private static AnalyticRevolutionExtension? ReadChart(BSplineSurface surface, bool alongU)
    {
        var rotationDegree = alongU ? surface.DegreeU : surface.DegreeV;
        var generatorDegree = alongU ? surface.DegreeV : surface.DegreeU;
        var generatorKnots = alongU ? surface.KnotsV : surface.KnotsU;
        if (rotationDegree != 2 || generatorDegree is not (1 or 2) || !IsClamped(generatorKnots, generatorDegree))
            return null;

        var rotationCount = alongU ? surface.ControlPointCountU : surface.ControlPointCountV;
        var generatorCount = alongU ? surface.ControlPointCountV : surface.ControlPointCountU;
        var reference = 0;
        var longest = 0d;
        for (var g = 0; g < generatorCount; g++)
        {
            var length = ReadControl(surface, alongU, 1, g).Point.OffsetFrom(ReadControl(surface, alongU, 0, g).Point).Length;
            if (length > longest)
                (reference, longest) = (g, length);
        }
        if (ReadCircularPath(surface, alongU, reference) is not { } orbit)
            return null;

        var initial = ReadControl(surface, alongU, 0, reference);
        if (!Frame3d.TryCreateFromStep(orbit.Center, orbit.Axis, initial.Point.OffsetFrom(orbit.Center), out var frame))
            return null;
        var tolerance = 1e-10 * orbit.Radius + 7.105427357601002e-15 * initial.Point.MaximumMagnitude;
        var origin = orbit.Center;
        var profile = new (double Radius, double Height, double Weight)[generatorCount];
        for (var g = 0; g < generatorCount; g++)
        {
            var control = ReadControl(surface, alongU, 0, g);
            var local = control.Point.OffsetFrom(origin);
            var radial = local.Dot(frame.XAxis);
            if (!(radial >= -tolerance && Math.Abs(local.Dot(frame.YAxis)) <= tolerance))
                return null;
            profile[g] = (radial, local.Dot(frame.ZAxis), control.Weight / initial.Weight);
        }

        // The rotation and generator must be independent in the original chart.
        // A spline on the same implicit surface can have a different rational chart.
        for (var r = 0; r < rotationCount; r++)
        {
            var row = ReadControl(surface, alongU, r, reference);
            var rotation = row.Point.OffsetFrom(origin).Divide(orbit.Radius);
            for (var g = 0; g < generatorCount; g++)
            {
                var control = ReadControl(surface, alongU, r, g);
                var (radius, height, weight) = profile[g];
                var expected = frame.ZAxis.Scale(height).Add(rotation.Scale(radius));
                var ratio = control.Weight / row.Weight;
                if (!(control.Point.OffsetFrom(origin).Subtract(expected).Length <= tolerance &&
                    ratio > 0 && double.IsFinite(ratio) && Math.Abs(ratio - weight) <= 1e-10 * weight))
                    return null;
            }
        }

        CircularGenerator? generator = null;
        if (generatorDegree == 1)
        {
            var (startRadius, startHeight, _) = profile[0];
            var (endRadius, endHeight, _) = profile[^1];
            var rise = endHeight - startHeight;
            var run = endRadius - startRadius;
            if (Math.Abs(rise) <= tolerance)
                return null;
            var slope = run / rise;
            var previous = 0d;
            foreach (var (radius, height, _) in profile.AsSpan(1))
            {
                var fraction = (height - startHeight) / rise;
                if (!(fraction > previous && Math.Abs(radius - startRadius - slope * (height - startHeight)) <= tolerance))
                    return null;
                previous = fraction;
            }
        }
        else
        {
            if (ReadCircularPath(surface, !alongU, 0) is not { } circle)
                return null;
            var relative = circle.Center.OffsetFrom(origin);
            var major = relative.Dot(frame.XAxis);
            if (!(major >= -tolerance))
                return null;
            if (major > tolerance)
            {
                origin = origin.Along(frame.ZAxis, relative.Dot(frame.ZAxis));
                if (!Frame3d.TryCreateFromStep(origin, frame.ZAxis, frame.XAxis, out frame))
                    return null;
                generator = new(circle.Center, circle.Angle, major);
            }
            else
            {
                generator = new(circle.Center, circle.Angle, 0, LimitContactToTurn: false);
            }
        }
        return new(frame, alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V, orbit.Angle, generator);
    }
}
