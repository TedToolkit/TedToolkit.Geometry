namespace TedToolkit.Geometry;

/// <summary>Describes the proved contact between offset face boundary loops.</summary>
public enum BrepOffsetWallContact
{
    /// <summary>The loops run along a shared stretch of boundary.</summary>
    RunAlong,
    /// <summary>The loops meet at a contact without crossing.</summary>
    Touch,
}

/// <summary>The displaced walls touch where the resulting solid would have zero thickness.</summary>
public sealed class BrepOffsetWallsTouchException : InvalidOperationException
{
    internal BrepOffsetWallsTouchException() : this(null) { }

    internal BrepOffsetWallsTouchException(BrepOffsetWallContact? contact) : base("The offset walls touch without crossing.") =>
        Contact = contact;

    /// <summary>Gets the contact proved by the offset, or <see langword="null"/> when its kind is unresolved.</summary>
    public BrepOffsetWallContact? Contact { get; }
}
