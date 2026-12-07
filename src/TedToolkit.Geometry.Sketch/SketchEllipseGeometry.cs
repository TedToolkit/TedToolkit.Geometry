namespace TedToolkit.Geometry.Sketch;

internal static class SketchEllipseGeometry
{
    internal static (Vector2d Point, Vector2d MajorDerivative, Vector2d MinorDerivative) Along(
        double major, double minor, double fraction, bool derivatives)
    {
        // The four rational quarters have the same length. Mirror one table through their axes.
        var step = 4 * fraction;
        var quarter = Math.Min(3, (int)step);
        var reversed = quarter is 1 or 3;
        var share = reversed ? quarter + 1 - step : step - quarter;
        var signX = quarter is 1 or 2 ? -1 : 1;
        var signY = quarter >= 2 ? -1 : 1;
        var weight = Math.Sqrt(0.5);
        var span = SketchConicGeometry.Create(new(0, minor), new(-major, minor), weight);
        Span<Vector2d> gradients = derivatives ? stackalloc Vector2d[3] : [];
        var parameter = SketchConicGeometry.AlongParameter(span, weight, share, gradients);
        var (at, tangent) = span.EvaluateWithDerivative(parameter);
        var point = new Vector2d(signX * (major + at.X), signY * at.Y);
        if (!derivatives)
            return (point, default, default);

        var basis = SketchConicGeometry.Basis(parameter, weight);
        var dtDa = gradients[0].X + gradients[1].X;
        var dtDb = gradients[1].Y + gradients[2].Y;
        return (point,
            new(signX * (basis.X + basis.Y + tangent.X * dtDa), signY * tangent.Y * dtDa),
            new(signX * tangent.X * dtDb, signY * (basis.Y + basis.Z + tangent.Y * dtDb)));
    }

    internal static Vector2d Perpendicular(Vector2d direction) => new(-direction.Y, direction.X);
}
