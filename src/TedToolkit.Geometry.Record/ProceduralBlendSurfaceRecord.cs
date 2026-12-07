// Adapts the procedural surface records in SolidCore's solidcore-record/src/brep/blend.rs. See NOTICE.

using static TedToolkit.Geometry.Record.BrepRecord;

namespace TedToolkit.Geometry.Record;

/// <summary>The authored analytic kind of a rolling-ball support stored as a spline form.</summary>
public enum ProceduralBlendSupportKindRecord
{
    /// <summary>A bounded free-form spline.</summary>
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
    /// <summary>A linear extrusion.</summary>
    Extrusion,
}

/// <summary>Stores a procedural blend's support, contact seed, and signed normal offset.</summary>
/// <param name="Surface">The surface in the seed's parameter chart.</param>
/// <param name="Seed">The initial UV contacts as a curve in the leader's parameter.</param>
/// <param name="SignedOffset">The signed offset of a constant section, or a nonzero value giving the side with a radius law.</param>
/// <param name="BallPatch">The optional spherical definition certified against a spline support.</param>
public sealed record ProceduralBlendSupportRecord(SurfaceRecord Surface, UvCurveRecord Seed, double SignedOffset,
    BallPatchSurfaceRecord? BallPatch = null)
{
    /// <summary>Gets the kind to validate against the stored support form.</summary>
    [System.Text.Json.Serialization.JsonIgnore(Condition = System.Text.Json.Serialization.JsonIgnoreCondition.WhenWritingDefault)]
    public ProceduralBlendSupportKindRecord SplineKind { get; init; }

    /// <summary>Whether the extrusion's linear parameter is U.</summary>
    [System.Text.Json.Serialization.JsonIgnore(Condition = System.Text.Json.Serialization.JsonIgnoreCondition.WhenWritingDefault)]
    public bool ExtrusionAlongU { get; init; }
}

/// <summary>Stores the data for a seeded chamfer or rolling-ball section in its authored definition parameters.</summary>
/// <param name="First">The first support and UV seed.</param>
/// <param name="Second">The second support and UV seed.</param>
/// <param name="Leader">The spatial guide defining the station planes.</param>
/// <param name="SectionOrder">Zero for a chord, one for a circle, or two through four for higher contact orders.</param>
/// <param name="StationTolerance">The finite positive contact solve tolerance in model units.</param>
/// <param name="RadiusLaw">The optional circular radius as the spline's X coordinate.</param>
/// <param name="Thumbweight">The optional fixed high-order weight. Null uses equal area for high-order sections.</param>
/// <param name="Chamfer">The requested size and reference wedge for a chord.</param>
public sealed record ProceduralBlendDefinitionRecord(ProceduralBlendSupportRecord First, ProceduralBlendSupportRecord Second,
    CurveRecord Leader, int SectionOrder, double StationTolerance, SplineCurveRecord? RadiusLaw = null,
    double? Thumbweight = null, ExactChamferRecord? Chamfer = null) : SurfaceRecord
{
    /// <summary>Validates the supported section combinations and the structure of their curves and supports.</summary>
    /// <exception cref="ArgumentException">A required input is absent or the record is invalid.</exception>
    public void ValidateStructure()
    {
        ValidateSupport(First);
        ValidateSupport(Second);
        Require(StationTolerance > 0 && double.IsFinite(StationTolerance), "A blend requires a finite positive station tolerance.");
        Require(Leader is SegmentRecord or SplineCurveRecord or HomogeneousSplineCurveRecord { Degree: > 0 } or
            CircleRecord { Radius: > 0 } or EllipseRecord or PolylineRecord or SurfaceIntersectionCurveRecord,
            "A blend requires a supported spatial leader.");
        ValidateCurve(Leader);

        var valid = SectionOrder switch
        {
            0 => RadiusLaw is null && Thumbweight is null && Chamfer is SetbackChamferRecord or AngledChamferRecord or ChordChamferRecord,
            1 => Thumbweight is null && Chamfer is null &&
                (RadiusLaw is not null || Math.Abs(First.SignedOffset) == Math.Abs(Second.SignedOffset)),
            >= 2 and <= 4 => RadiusLaw is null && Chamfer is null &&
                (Thumbweight is null || double.IsFinite(Thumbweight.Value) && Thumbweight.Value < 1),
            _ => false,
        };
        Require(valid, "The section order requires compatible offsets, radius law, shape weight, and chamfer data.");
        if (RadiusLaw is not null)
            ValidateCurve(RadiusLaw);
    }

    private static void ValidateSupport(ProceduralBlendSupportRecord? support)
    {
        Require(support is not null && support.Seed is not null && support.SignedOffset != 0 &&
            double.IsFinite(support.SignedOffset), "A support requires a finite nonzero offset and a UV seed.");
        support.Seed.ValidateStructure();
        switch (support.Surface)
        {
            case PlaneSurfaceRecord plane:
                Require(plane.Origin.IsFinite && plane.AxisU.IsFinite && plane.AxisV.IsFinite, "Invalid planar support.");
                break;
            case PlaneThroughPointsRecord plane:
                Require(plane.Origin.IsFinite && plane.PointU.IsFinite && plane.PointV.IsFinite, "Invalid planar support.");
                break;
            case CylinderSurfaceRecord cylinder:
                Require(cylinder.Frame.Origin.IsFinite && cylinder.Frame.XAxis.IsFinite && cylinder.Frame.YAxis.IsFinite &&
                    cylinder.Radius > 0 && double.IsFinite(cylinder.Radius), "Invalid cylinder support.");
                break;
            case SplineSurfaceRecord spline:
                spline.ValidateStructure();
                break;
            case HomogeneousSplineSurfaceRecord spline:
                spline.ValidateStructure();
                break;
            default:
                throw new ArgumentException("A procedural blend requires a plane, cylinder, or spline support.");
        }
        if (support.BallPatch is { } ball)
            Require(support.Surface is SplineSurfaceRecord && ball.Center.IsFinite && ball.Radius > 0 &&
                double.IsFinite(ball.Radius), "A ball support requires a finite sphere and a spline form.");
        Require(Enum.IsDefined(support.SplineKind) && (!support.ExtrusionAlongU || support.SplineKind == ProceduralBlendSupportKindRecord.Extrusion),
            "The stored spline support kind or extrusion axis is invalid.");
        if (support.SplineKind != ProceduralBlendSupportKindRecord.Free)
            Require(support.Surface is SplineSurfaceRecord && support.BallPatch is null,
                "An analytic spline kind requires a Cartesian spline form.");
    }
}

/// <summary>Stores the affine chart map from a spline form to the leader and section axes.</summary>
/// <param name="Offset">The leader and section coordinates at the form origin.</param>
/// <param name="Scale">The nonzero leader and section scalars.</param>
/// <param name="SwapAxes">Whether the form's V axis drives the leader.</param>
public readonly record struct ProceduralBlendMapRecord(Coordinate2 Offset, Coordinate2 Scale, bool SwapAxes = false);

/// <summary>Stores a procedural blend definition beside its spline form in a possibly different chart.</summary>
/// <param name="Definition">The exact evaluator's construction data.</param>
/// <param name="Form">The spline form in the surface's chart.</param>
/// <param name="FormDeviationBound">The supplied model-space deviation bound of the form.</param>
/// <param name="Map">The affine correspondence from form parameters to definition parameters.</param>
public sealed record ProceduralBlendSurfaceRecord(ProceduralBlendDefinitionRecord Definition, SplineSurfaceRecord Form,
    double FormDeviationBound, ProceduralBlendMapRecord Map) : SurfaceRecord
{
    /// <summary>Whether the form includes a certified continuation past the section's feet.</summary>
    [System.Text.Json.Serialization.JsonIgnore(Condition = System.Text.Json.Serialization.JsonIgnoreCondition.WhenWritingDefault)]
    public bool HasSectionContinuation { get; init; }

    /// <summary>Validates the stored definition, spline form, positive bound, and nonsingular map.</summary>
    /// <exception cref="ArgumentException">The record is incomplete or invalid.</exception>
    public void ValidateStructure()
    {
        Require(Form is not null, "A procedural blend requires a spline form.");
        ProceduralBlendFaceRecord.Validate(Definition, FormDeviationBound, Map);
        Form.ValidateStructure();
    }
}

/// <summary>Stores a procedural definition against the form already stored by a B-rep face.</summary>
/// <param name="Definition">The exact evaluator's construction data.</param>
/// <param name="FormDeviationBound">The positive model-space deviation to prove when adopting the definition.</param>
/// <param name="Map">The map from the modeled face chart to the definition parameters.</param>
public sealed record ProceduralBlendFaceRecord(ProceduralBlendDefinitionRecord Definition, double FormDeviationBound,
    ProceduralBlendMapRecord Map)
{
    /// <summary>Whether certification permits the face's section to continue beyond its feet.</summary>
    [System.Text.Json.Serialization.JsonIgnore(Condition = System.Text.Json.Serialization.JsonIgnoreCondition.WhenWritingDefault)]
    public bool HasSectionContinuation { get; init; }

    /// <summary>Validates the definition, bound, and map independently of the face's form.</summary>
    /// <exception cref="ArgumentException">A required input is absent or invalid.</exception>
    public void ValidateStructure() => Validate(Definition, FormDeviationBound, Map);

    internal static void Validate(ProceduralBlendDefinitionRecord? definition, double bound, ProceduralBlendMapRecord map)
    {
        Require(definition is not null && bound > 0 && double.IsFinite(bound),
            "A procedural blend requires its definition and a finite positive deviation bound.");
        Require(map.Offset.IsFinite && map.Scale.IsFinite && map.Scale.X != 0 && map.Scale.Y != 0,
            "The form requires a finite nonsingular parameter map.");
        definition.ValidateStructure();
    }
}
