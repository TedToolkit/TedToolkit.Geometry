using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>A shaped end's scaling law in the joint's parameters.</summary>
/// <param name="Tip">The parameter at the collapsed section.</param>
/// <param name="FullSection">The parameter at the full-sized section.</param>
/// <param name="Rounded">True for a quarter-round transition. False for a taper.</param>
public readonly record struct WeldBeadEndRampRecord(double Tip, double FullSection, bool Rounded);

/// <summary>The original data and rigid placements used to reproduce one weld section face.</summary>
/// <param name="Leader">The original joint curve.</param>
/// <param name="FirstSupport">The original first support and toe side.</param>
/// <param name="SecondSupport">The original second support and toe side.</param>
/// <param name="Start">The smaller leader parameter of the face.</param>
/// <param name="End">The larger leader parameter of the face.</param>
/// <param name="FirstLeg">The full-sized distance to the first toe.</param>
/// <param name="SecondLeg">The full-sized distance to the second toe.</param>
/// <param name="Sagitta">The full-sized signed height above the chord.</param>
/// <param name="Tolerance">The tolerance used to fit section stations.</param>
/// <param name="Ramp">The shaped-end law when the face is an end zone.</param>
/// <param name="Placements">Rigid motions after rebuilding, in application order.</param>
public sealed record WeldBeadSectionDefinitionRecord(CurveRecord Leader, WeldBeadSupportRecord FirstSupport,
    WeldBeadSupportRecord SecondSupport, double Start, double End, double FirstLeg, double SecondLeg, double Sagitta,
    double Tolerance, WeldBeadEndRampRecord? Ramp = null,
    [property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)] ImmutableArray<FrameRecord> Placements = default) : SurfaceRecord
{
    /// <summary>Validates the portable input geometry and section parameters.</summary>
    /// <exception cref="ArgumentException">A required input, an end zone or a placement is invalid.</exception>
    public void ValidateStructure()
    {
        if (Leader is null || FirstSupport?.Surface is null || SecondSupport?.Surface is null ||
            !(double.IsFinite(End - Start) && Start < End &&
            FirstLeg > 0 && double.IsFinite(FirstLeg) && SecondLeg > 0 && double.IsFinite(SecondLeg) &&
            double.IsFinite(Sagitta) && Tolerance > 0 && double.IsFinite(Tolerance)))
            throw new ArgumentException("The weld face definition has invalid parameters.");
        Leader.ValidateStructure();
        if (Ramp is { } end && (Math.Min(end.Tip, end.FullSection) != Start || Math.Max(end.Tip, end.FullSection) != End))
            throw new ArgumentException("The end zone must occupy the face's entire span.");
        if (!Placements.IsDefaultOrEmpty)
            foreach (var placement in Placements)
                if (!placement.Origin.IsFinite || !placement.XAxis.IsFinite || !placement.YAxis.IsFinite)
                    throw new ArgumentException("The weld definition has an invalid placement.");
    }
}
