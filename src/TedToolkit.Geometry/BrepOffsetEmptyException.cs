namespace TedToolkit.Geometry;

/// <summary>The inward offset consumes the entire source solid.</summary>
public sealed class BrepOffsetEmptyException : InvalidOperationException
{
    internal BrepOffsetEmptyException() : base("The inward offset consumes the entire solid.") { }
}
