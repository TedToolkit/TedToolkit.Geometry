namespace TedToolkit.Geometry.Record;

/// <summary>The outcome of subtracting two oriented source facet boundaries.</summary>
public enum FacetDifferenceStatusRecord
{
    /// <summary>The bounds do not overlap beyond the tolerance. The original boundary remains.</summary>
    Unchanged,
    /// <summary>The subtraction produced a possibly empty faceted boundary.</summary>
    Facets,
    /// <summary>The tolerance, budget, positions or triangle indices are invalid.</summary>
    Invalid,
    /// <summary>The cumulative classification budget or result capacity was exceeded.</summary>
    Limit,
}
