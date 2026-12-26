using System.Collections.Immutable;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>Represents the data defining a parameterized surface.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(PlaneSurfaceRecord), "plane")]
[JsonDerivedType(typeof(PlaneThroughPointsRecord), "planeThroughPoints")]
[JsonDerivedType(typeof(CylinderSurfaceRecord), "cylinder")]
[JsonDerivedType(typeof(ConeSurfaceRecord), "cone")]
[JsonDerivedType(typeof(SphereSurfaceRecord), "sphere")]
[JsonDerivedType(typeof(TorusSurfaceRecord), "torus")]
[JsonDerivedType(typeof(ToroidalSurfaceRecord), "toroidal")]
[JsonDerivedType(typeof(SplineSurfaceRecord), "spline")]
[JsonDerivedType(typeof(TSplineSurfaceRecord), "tSpline")]
[JsonDerivedType(typeof(HomogeneousSplineSurfaceRecord), "homogeneousSpline")]
[JsonDerivedType(typeof(PlacedRevolutionSurfaceRecord), "placedRevolution")]
[JsonDerivedType(typeof(LinearExtrusionSurfaceRecord), "linearExtrusion")]
[JsonDerivedType(typeof(BallPatchSurfaceRecord), "ballPatch")]
[JsonDerivedType(typeof(ExactRoundSurfaceRecord), "exactRound")]
[JsonDerivedType(typeof(ProceduralBlendDefinitionRecord), "proceduralBlendDefinition")]
[JsonDerivedType(typeof(ProceduralBlendSurfaceRecord), "proceduralBlend")]
[JsonDerivedType(typeof(MixedCornerDefinitionRecord), "mixedCornerDefinition")]
[JsonDerivedType(typeof(MixedCornerSurfaceRecord), "mixedCorner")]
[JsonDerivedType(typeof(SetbackCornerDefinitionRecord), "setbackCornerDefinition")]
[JsonDerivedType(typeof(SetbackCornerSurfaceRecord), "setbackCorner")]
[JsonDerivedType(typeof(SectionBlendDefinitionRecord), "sectionBlendDefinition")]
[JsonDerivedType(typeof(WeldBeadSectionDefinitionRecord), "weldBeadSectionDefinition")]
[JsonDerivedType(typeof(DraftedFaceSurfaceRecord), "draftedFaceSurface")]
[JsonDerivedType(typeof(OffsetFaceDefinitionRecord), "offsetFaceDefinition")]
public abstract record SurfaceRecord;

/// <summary>Maps an offset face's form coordinates to its basis chart.</summary>
public readonly record struct OffsetFaceParameterMapRecord(Coordinate2 Origin, Coordinate2 Scale, bool SwapAxes = false);

/// <summary>Stores the basis, signed normal distance, and agreement bound of a certified offset face.</summary>
public sealed record OffsetFaceDefinitionRecord(SurfaceRecord Basis, double Distance, double FormDeviationBound,
    OffsetFaceParameterMapRecord ParameterMap) : SurfaceRecord;

/// <summary>Represents an affine plane whose U and V coordinates are unbounded.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(PlaneSurfaceRecord), "plane")]
[JsonDerivedType(typeof(PlaneThroughPointsRecord), "planeThroughPoints")]
public abstract record PlanarSurfaceRecord : SurfaceRecord;

/// <summary>Represents an affine plane defined by its origin and tangent vectors.</summary>
public sealed record PlaneSurfaceRecord(Coordinate3 Origin, Coordinate3 AxisU, Coordinate3 AxisV) : PlanarSurfaceRecord;

/// <summary>Represents an affine plane defined by the points at (0, 0), (1, 0), and (0, 1).</summary>
public sealed record PlaneThroughPointsRecord(Coordinate3 Origin, Coordinate3 PointU, Coordinate3 PointV) : PlanarSurfaceRecord;

/// <summary>Represents the origin and two in-plane axes of a right-handed frame.</summary>
public readonly record struct FrameRecord(Coordinate3 Origin, Coordinate3 XAxis, Coordinate3 YAxis);

/// <summary>Represents a circular cylinder in angle and axial-distance parameters.</summary>
public sealed record CylinderSurfaceRecord(FrameRecord Frame, double Radius) : SurfaceRecord;

/// <summary>Represents a circular cone whose signed half angle is in radians.</summary>
public sealed record ConeSurfaceRecord(FrameRecord Frame, double RadiusAtOrigin, double HalfAngleRadians) : SurfaceRecord;

/// <summary>Represents a sphere in longitude and latitude parameters.</summary>
public sealed record SphereSurfaceRecord(FrameRecord Frame, double Radius) : SurfaceRecord;

/// <summary>Represents a ring torus with the tube angle offset in radians.</summary>
public sealed record TorusSurfaceRecord(FrameRecord Frame, double MajorRadius, double MinorRadius, double TubeStartRadians)
    : SurfaceRecord;

/// <summary>Represents a toroidal chart in two angular parameters measured in radians.</summary>
/// <param name="Frame">The center and orientation of the toroidal surface.</param>
/// <param name="MajorRadius">The signed offset from the axis to the tube center.</param>
/// <param name="MinorRadius">The positive radius of the tube.</param>
/// <param name="SelectOuter">The optional branch hint from a degenerate toroidal entity.</param>
public sealed record ToroidalSurfaceRecord(FrameRecord Frame, double MajorRadius, double MinorRadius, bool? SelectOuter)
    : SurfaceRecord;

/// <summary>Represents a surface of revolution followed by a homogeneous placement.</summary>
/// <param name="Profile">The generating line segment, polyline, conic, or spline.</param>
/// <param name="AxisOrigin">A point on the rotation axis before placement.</param>
/// <param name="AxisDirection">The rotation direction before placement.</param>
/// <param name="PlacementMatrix">The sixteen coefficients in row-major order for row vectors.</param>
/// <param name="ProfileParameterFirst">True for (profile, angle) parameter order. Otherwise the angle comes first.</param>
public sealed record PlacedRevolutionSurfaceRecord(CurveRecord Profile, Coordinate3 AxisOrigin, Coordinate3 AxisDirection,
    ImmutableArray<double> PlacementMatrix, bool ProfileParameterFirst) : SurfaceRecord;

/// <summary>Represents a surface swept by translating a profile along a fixed vector.</summary>
/// <param name="Profile">The generating curve at V equal to zero. Its parameter is U.</param>
/// <param name="TranslationPerUnit">The displacement for a unit increase in V.</param>
public sealed record LinearExtrusionSurfaceRecord(CurveRecord Profile, Coordinate3 TranslationPerUnit) : SurfaceRecord
{
    /// <summary>Gets the generating rectangle when this definition labels a bounded spline face.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public FaceDomainRecord? AnalyticDomain { get; init; }

    /// <summary>Gets whether the associated face spline stores the profile along V.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public bool SplineAxesSwapped { get; init; }
}

/// <summary>Represents a spherical face label whose U and V geometry comes from its spline support.</summary>
public sealed record BallPatchSurfaceRecord(Coordinate3 Center, double Radius) : SurfaceRecord;

/// <summary>Represents a tensor-product spline support. Its controls are ordered by U, then V.</summary>
public sealed record SplineSurfaceRecord(int DegreeU, int DegreeV, ImmutableArray<Coordinate3> Controls,
    ImmutableArray<double> KnotsU, ImmutableArray<double> KnotsV, ImmutableArray<double> Weights) : SurfaceRecord
{
    /// <summary>Validates spline dimensions, knot ordering, and finite control values.</summary>
    /// <exception cref="ArgumentException">The dimensions, knots, controls, or weights are invalid.</exception>
    public void ValidateStructure()
    {
        var countU = BrepRecord.AxisCount(DegreeU, KnotsU);
        var countV = BrepRecord.AxisCount(DegreeV, KnotsV);
        BrepRecord.Require(!Controls.IsDefault && (long)countU * countV == Controls.Length, "Invalid spline surface dimensions.");
        BrepRecord.ValidateControls(Controls, Weights);
    }
}

/// <summary>Represents a tensor-product spline with weighted numerators and signed or zero weights, in U-then-V order.</summary>
public sealed record HomogeneousSplineSurfaceRecord(int DegreeU, int DegreeV, ImmutableArray<HomogeneousCoordinate3> Controls,
    ImmutableArray<double> KnotsU, ImmutableArray<double> KnotsV) : SurfaceRecord
{
    /// <summary>Validates grid dimensions, knot ordering, and finite homogeneous values.</summary>
    /// <exception cref="ArgumentException">A dimension, knot, or homogeneous control is invalid.</exception>
    public void ValidateStructure()
    {
        var countU = BrepRecord.AxisCount(DegreeU, KnotsU, minimumDegree: 0);
        var countV = BrepRecord.AxisCount(DegreeV, KnotsV, minimumDegree: 0);
        BrepRecord.Require(!Controls.IsDefault && (long)countU * countV == Controls.Length &&
            Controls.All(control => control.IsFinite), "Invalid homogeneous surface controls.");
    }
}
