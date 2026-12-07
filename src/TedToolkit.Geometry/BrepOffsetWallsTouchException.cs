namespace TedToolkit.Geometry;

/// <summary>The displaced walls touch where the resulting solid would have zero thickness.</summary>
public sealed class BrepOffsetWallsTouchException : InvalidOperationException
{
    internal BrepOffsetWallsTouchException() : base("The offset walls touch without crossing.") { }
}
