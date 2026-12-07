// Adapts SolidCore's solidcore-record/src/brep/blend.rs. See NOTICE.

using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>Identifies the spine class recorded for an exact round.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<ExactRoundClassRecord>))]
public enum ExactRoundClassRecord
{
    /// <summary>A straight spine.</summary>
    Line,
    /// <summary>A circular spine.</summary>
    Circle,
    /// <summary>A stationary center.</summary>
    Point,
    /// <summary>A chamfer between planes.</summary>
    Chord,
    /// <summary>A conic spine.</summary>
    Conic,
    /// <summary>One branch of a pair of conics.</summary>
    ConicPair,
    /// <summary>A nodal quartic spine.</summary>
    NodalQuartic,
}

/// <summary>Identifies the analytic kind associated with a support spline.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<BlendSupportKindRecord>))]
public enum BlendSupportKindRecord
{
    /// <summary>A free-form spline.</summary>
    Free,
    /// <summary>A plane.</summary>
    Plane,
    /// <summary>A cylinder.</summary>
    Cylinder,
    /// <summary>A cone.</summary>
    Cone,
    /// <summary>A sphere.</summary>
    Sphere,
    /// <summary>A torus.</summary>
    Torus,
}

/// <summary>Identifies the geometric kind of the exact output spline.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<ExactRoundNetKindRecord>))]
public enum ExactRoundNetKindRecord
{
    /// <summary>A plane.</summary>
    Plane,
    /// <summary>A cylinder.</summary>
    Cylinder,
    /// <summary>A cone.</summary>
    Cone,
    /// <summary>A sphere.</summary>
    Sphere,
    /// <summary>A torus.</summary>
    Torus,
    /// <summary>A section revolved about its spine axis.</summary>
    Revolution,
    /// <summary>A rational patch on the stationary ball.</summary>
    BallPatch,
    /// <summary>An exact rational spline.</summary>
    BSpline,
}

/// <summary>Stores a support, its sample parameters and the signed offset along its normal.</summary>
public sealed record ExactRoundContactRecord(BlendSupportKindRecord Kind, SurfaceRecord Form,
    Coordinate2 Parameters, double CenterOffset);

/// <summary>Stores the affine map from the selected face coordinate to the leader parameter.</summary>
public readonly record struct ExactRoundLeaderMapRecord(double Offset, double Scale, bool AlongV);

/// <summary>Stores the chamfer's requested dimensions at the original wedge angle in radians.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(SetbackChamferRecord), "setbacks")]
[JsonDerivedType(typeof(AngledChamferRecord), "angle")]
[JsonDerivedType(typeof(ChordChamferRecord), "chord")]
public abstract record ExactChamferRecord(double WedgeAngleRadians);

/// <summary>Stores both setbacks along the supports.</summary>
public sealed record SetbackChamferRecord(double FirstDistance, double SecondDistance, double WedgeAngleRadians)
    : ExactChamferRecord(WedgeAngleRadians);

/// <summary>Stores the setback and angle relative to the first support.</summary>
public sealed record AngledChamferRecord(double Distance, double AngleRadians, double WedgeAngleRadians)
    : ExactChamferRecord(WedgeAngleRadians);

/// <summary>Stores the length of the chord between the supports.</summary>
public sealed record ChordChamferRecord(double Length, double WedgeAngleRadians) : ExactChamferRecord(WedgeAngleRadians);

/// <summary>Stores the construction data of an exact round or chord chamfer beside the face's spline form.</summary>
public sealed record ExactRoundSurfaceRecord(ExactRoundClassRecord Class, ExactRoundContactRecord First, ExactRoundContactRecord Second,
    double Radius, int SectionOrder, Coordinate3 ClassificationCenter, double ClassificationTolerance, bool BallOnCollapsedSupport,
    bool RadiiCanChange, CurveRecord? Leader, ExactRoundLeaderMapRecord LeaderMap, ExactRoundNetKindRecord NetKind,
    ExactChamferRecord? Chamfer = null) : SurfaceRecord
{
    /// <summary>Gets the signed height of an order-zero weld face above its chord.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public double Sagitta { get; init; }
}

public sealed partial record BrepRecord
{
    private static void ValidateExactRound(ExactRoundSurfaceRecord round)
    {
        Require(Enum.IsDefined(round.Class) && Enum.IsDefined(round.NetKind), "Invalid exact round class or net kind.");
        ValidateRoundContact(round.First);
        ValidateRoundContact(round.Second);
        Require(double.IsFinite(round.Radius) && double.IsFinite(round.Sagitta) && round.ClassificationCenter.IsFinite && double.IsFinite(round.ClassificationTolerance) &&
            double.IsFinite(round.LeaderMap.Offset) && double.IsFinite(round.LeaderMap.Scale) && round.LeaderMap.Scale != 0,
            "An exact round needs finite inputs and a nonsingular leader map.");
        if (round.Class == ExactRoundClassRecord.Chord)
        {
            Require(round.Radius == 0 && round.SectionOrder == 0 && IsFiniteChamfer(round.Chamfer),
                "An exact chord requires finite chamfer sizes, zero radius and section order zero.");
            Require(round.Sagitta == 0 || round.NetKind is ExactRoundNetKindRecord.Cylinder or ExactRoundNetKindRecord.BSpline,
                "A weld face with nonzero sagitta requires a cylindrical or spline form.");
        }
        else
        {
            Require(round.Radius > 0 && round.SectionOrder == 1 && round.Sagitta == 0 && round.Chamfer is null,
                "An exact round requires a positive radius and a circular section.");
        }

        if (round.Leader is { } leader)
        {
            Require(leader is SplineCurveRecord or HomogeneousSplineCurveRecord { Degree: > 0 },
                "An exact round's leader requires a spatial spline with positive degree.");
            ValidateCurve(leader);
        }
    }

    private static void ValidateRoundContact(ExactRoundContactRecord? contact)
    {
        Require(contact is not null && Enum.IsDefined(contact.Kind) && contact.Parameters.IsFinite &&
            double.IsFinite(contact.CenterOffset), "Invalid exact round contact.");
        switch (contact.Form)
        {
            case SplineSurfaceRecord spline:
                spline.ValidateStructure();
                break;
            case HomogeneousSplineSurfaceRecord spline:
                spline.ValidateStructure();
                Require(spline.DegreeU > 0 && spline.DegreeV > 0, "An exact round's support requires positive degrees.");
                break;
            default:
                throw new ArgumentException("An exact round's support requires a spline form.");
        }
    }

    private static bool IsFiniteChamfer(ExactChamferRecord? chamfer) =>
        chamfer is not null && double.IsFinite(chamfer.WedgeAngleRadians) && chamfer switch
        {
            SetbackChamferRecord sizes => double.IsFinite(sizes.FirstDistance) && double.IsFinite(sizes.SecondDistance),
            AngledChamferRecord sizes => double.IsFinite(sizes.Distance) && double.IsFinite(sizes.AngleRadians),
            ChordChamferRecord size => double.IsFinite(size.Length),
            _ => false,
        };
}
