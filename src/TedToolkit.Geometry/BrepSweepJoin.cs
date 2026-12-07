namespace TedToolkit.Geometry;

/// <summary>How a selected-entity sweep joins the generated topology to the source.</summary>
public enum BrepSweepJoin
{
    /// <summary>Retains the generated sheets and wires as independent topology.</summary>
    Separate,

    /// <summary>Joins corresponding boundaries and builds the swept material cells.</summary>
    Stitch,

    /// <summary>Imprints and merges the generated pieces as interfaces into the source.</summary>
    Piecewise,
}
