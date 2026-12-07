namespace TedToolkit.Geometry;

/// <summary>The derivative order sampled from supports for a boundary blend.</summary>
public enum BoundaryBlendContinuity
{
    /// <summary>Connect the rails by straight rulings without reading support derivatives.</summary>
    Ruled,
    /// <summary>Use tangent vectors from the support surfaces.</summary>
    G1,
    /// <summary>Use tangents and second directional derivatives from the support surfaces.</summary>
    G2,
    /// <summary>Use directional derivatives through third order from the support surfaces.</summary>
    G3,
}

/// <summary>Selects the transverse directions of the boundary blend.</summary>
[Flags]
public enum BoundaryBlendCusps
{
    /// <summary>Depart the first face and enter the second in the ordinary directions.</summary>
    None = 0,
    /// <summary>Flip the transverse component at the first rail.</summary>
    Start = 1,
    /// <summary>Flip the transverse component at the second rail.</summary>
    End = 2,
    /// <summary>Flip the transverse component at both rails.</summary>
    Both = Start | End,
}

/// <summary>Selects the edge direction convention used to choose the finishing tangent.</summary>
public enum BoundaryBlendDirection
{
    /// <summary>Use the ordinary finishing direction before applying a cusp.</summary>
    Aligned,
    /// <summary>Flip the finishing direction before applying a cusp. Rail sample order remains increasing.</summary>
    Opposite,
    /// <summary>Choose the direction with the smaller sum of distances over eleven paired rail samples.</summary>
    Automatic,
}

/// <summary>Controls the directional derivatives of a face-edge blend.</summary>
/// <param name="Continuity">The SolidCore derivative mode. The ruled mode uses the rail geometry alone.</param>
/// <param name="Cusps">Which ends flip their transverse direction.</param>
/// <param name="Direction">The finishing tangent convention. Both rails are sampled in increasing parameter order.</param>
/// <param name="FirstStationTangentFactor">The finite nonnegative factor on both boundary tangents at the first station.
/// Zero uses the native support tangent lengths along the whole blend.</param>
/// <param name="LastStationTangentFactor">The finite nonnegative factor on both boundary tangents at the last station.
/// Positive factors multiply the distance between rails and interpolate linearly across stations.
/// A zero factor at the last station uses the support tangent lengths there.</param>
public sealed record BoundaryBlendOptions(
    BoundaryBlendContinuity Continuity = BoundaryBlendContinuity.G2,
    BoundaryBlendCusps Cusps = BoundaryBlendCusps.None,
    BoundaryBlendDirection Direction = BoundaryBlendDirection.Aligned,
    double FirstStationTangentFactor = 1,
    double LastStationTangentFactor = 1);
