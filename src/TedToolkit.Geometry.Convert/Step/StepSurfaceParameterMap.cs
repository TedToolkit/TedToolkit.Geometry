namespace TedToolkit.Geometry.Convert.Step;

/// <summary>Maps kernel surface parameters and directions to the written STEP chart.</summary>
/// <remarks><see cref="Map"/> includes any shift of the parameter origin.</remarks>
/// <param name="SourceU">The image of a unit displacement along the source U axis.</param>
/// <param name="SourceV">The image of a unit displacement along the source V axis.</param>
public readonly record struct StepSurfaceParameterMap(Vector2d SourceU, Vector2d SourceV)
{
    /// <summary>The map between identical parameter charts.</summary>
    public static StepSurfaceParameterMap Identity { get; } = new(new(1, 0), new(0, 1));

    /// <summary>Gets the signed area scale. A negative value reverses the natural surface normal.</summary>
    public double Determinant => SourceU.X * SourceV.Y - SourceU.Y * SourceV.X;

    internal Vector2d Offset { get; init; }

    /// <summary>Maps a kernel parameter pair to the written U and V coordinates.</summary>
    public Point2d Map(Point2d point) => new(
        SourceU.X * point.X + SourceV.X * point.Y + Offset.X,
        SourceU.Y * point.X + SourceV.Y * point.Y + Offset.Y);

    internal bool UsesOriginalDirections
    {
        get
        {
            const double roundoff = 16 * 2.220446049250313e-16;
            return Math.Abs(SourceU.X - 1) <= roundoff && Math.Abs(SourceU.Y) <= roundoff &&
                Math.Abs(SourceV.X) <= roundoff && Math.Abs(SourceV.Y - 1) <= roundoff;
        }
    }
}
