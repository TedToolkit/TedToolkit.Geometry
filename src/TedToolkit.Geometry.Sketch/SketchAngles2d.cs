namespace TedToolkit.Geometry.Sketch;

internal static class SketchAngles2d
{
    public static double Wrap(double angle)
    {
        angle %= Math.Tau;
        if (angle > Math.PI)
            return angle - Math.Tau;

        return angle < -Math.PI ? angle + Math.Tau : angle;
    }

    public static double Positive(double angle)
    {
        angle %= Math.Tau;
        return angle < 0 ? angle + Math.Tau : angle;
    }

    public static double Between(Vector2d first, Vector2d second) =>
        Math.Atan2(first.Cross(second), first.Dot(second));

    public static Vector2d Gradient(Vector2d direction)
    {
        var squaredLength = direction.LengthSquared;
        return squaredLength > 0 ? new(-direction.Y / squaredLength, direction.X / squaredLength) : default;
    }

    public static Vector2d Perpendicular(Vector2d vector) => new(-vector.Y, vector.X);
}
