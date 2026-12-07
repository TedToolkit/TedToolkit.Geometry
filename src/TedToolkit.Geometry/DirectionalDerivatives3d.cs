namespace TedToolkit.Geometry;

/// <summary>A position and its available derivatives along one parameter-space direction.</summary>
/// <param name="Position">The evaluated position.</param>
/// <param name="First">The first directional derivative, or null when unavailable.</param>
/// <param name="Second">The second directional derivative, or null when unavailable.</param>
/// <param name="Third">The third directional derivative, or null when unavailable.</param>
public readonly record struct DirectionalDerivatives3d(
    Point3d Position, Vector3d? First, Vector3d? Second, Vector3d? Third)
{
    internal bool IsFinite => Position.IsFinite &&
        First is not { IsFinite: false } && Second is not { IsFinite: false } && Third is not { IsFinite: false };
}
