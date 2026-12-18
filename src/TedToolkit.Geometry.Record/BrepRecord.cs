using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Record;

/// <summary>A position or vector expressed by three double-precision coordinates.</summary>
public readonly record struct Coordinate3(double X, double Y, double Z)
{
    internal bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);
}

/// <summary>A spatial numerator and weight in a homogeneous spline control net.</summary>
public readonly record struct HomogeneousCoordinate3(Coordinate3 Numerator, double Weight)
{
    internal bool IsFinite => Numerator.IsFinite && double.IsFinite(Weight);
}

/// <summary>Optional per-entity density and effective thickness or radius.</summary>
public readonly record struct MassAttributeRecord(double Density, double Dimension);

/// <summary>A parameterized support curve. Edge intervals and face uses provide its limits.</summary>
[JsonPolymorphic]
[JsonDerivedType(typeof(SplineCurveRecord), "spline")]
[JsonDerivedType(typeof(SegmentRecord), "segment")]
[JsonDerivedType(typeof(CircleRecord), "circle")]
[JsonDerivedType(typeof(EllipseRecord), "ellipse")]
[JsonDerivedType(typeof(PolylineRecord), "polyline")]
[JsonDerivedType(typeof(HomogeneousSplineCurveRecord), "homogeneousSpline")]
[JsonDerivedType(typeof(SurfaceIntersectionCurveRecord), "surfaceIntersection")]
[JsonDerivedType(typeof(CurveOnSurfaceRecord), "curveOnSurface")]
[JsonDerivedType(typeof(SplineCurve2dRecord), "uvSpline")]
[JsonDerivedType(typeof(HomogeneousSplineCurve2dRecord), "uvHomogeneousSpline")]
public abstract record CurveRecord
{
    /// <summary>Validates the encoded coordinates and control-net structure.</summary>
    /// <exception cref="ArgumentException">The encoded data is invalid.</exception>
    public virtual void ValidateStructure() => BrepRecord.ValidateCurve(this);
}

/// <summary>A polynomial or rational B-spline with expanded knots and Cartesian controls.</summary>
public sealed record SplineCurveRecord(int Degree, ImmutableArray<Coordinate3> Controls, ImmutableArray<double> Knots,
    ImmutableArray<double> Weights) : CurveRecord;

/// <summary>A segment with parameters zero and one at its endpoints.</summary>
public sealed record SegmentRecord(Coordinate3 Start, Coordinate3 End) : CurveRecord;

/// <summary>A circle whose angle starts at the X axis of its frame.</summary>
public sealed record CircleRecord(Coordinate3 Center, Coordinate3 XAxis, Coordinate3 YAxis, double Radius) : CurveRecord;

/// <summary>An ellipse on an oriented frame with a positive radius along each in-plane axis.</summary>
/// <remarks>The parameter is the angle in radians measured from the frame's X axis.</remarks>
public sealed record EllipseRecord(Coordinate3 Center, Coordinate3 XAxis, Coordinate3 YAxis, double XRadius, double YRadius) : CurveRecord;

/// <summary>A chain of segments parameterized in unit steps through its ordered vertices.</summary>
public sealed record PolylineRecord(ImmutableArray<Coordinate3> Points) : CurveRecord;

/// <summary>A B-spline with expanded knots and homogeneous controls. Weights may be signed or zero.</summary>
public sealed record HomogeneousSplineCurveRecord(int Degree, ImmutableArray<HomogeneousCoordinate3> Controls,
    ImmutableArray<double> Knots) : CurveRecord;

/// <summary>Represents an intersection of two surface supports guided by a spatial leader curve.</summary>
/// <remarks>The portable record accepts finite tolerances from 0 through 1,000 millimeters.</remarks>
public sealed record SurfaceIntersectionCurveRecord(SurfaceRecord FirstSurface, SurfaceRecord SecondSurface,
    CurveRecord Leader, double Tolerance) : CurveRecord;

/// <summary>A spatial curve defined by a UV spline evaluated on a tensor-product surface.</summary>
/// <param name="Surface">The surface supplying the positions.</param>
/// <param name="Parameters">The spline storing U and V in X and Y with zero Z.</param>
/// <param name="SurfaceDomain">The UV rectangle used to clamp the parameter coordinates.</param>
/// <param name="ContinueEndSpans">Whether to continue the boundary spans outside the natural surface domain.</param>
/// <param name="UseStoredUv">Whether to evaluate the stored UV without clamping, as in legacy geometry.</param>
public sealed record CurveOnSurfaceRecord(SplineSurfaceRecord Surface, SplineCurveRecord Parameters,
    FaceDomainRecord SurfaceDomain, bool ContinueEndSpans = false, bool UseStoredUv = false) : CurveRecord;

/// <summary>A topological vertex and its optional attribute.</summary>
public sealed record VertexRecord(Coordinate3 Point, MassAttributeRecord? MassAttribute)
{
    /// <summary>Gets the vertex tolerance in model units. Zero represents an exact vertex.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public double Tolerance { get; init; }
}

/// <summary>A shared edge in its intrinsic direction with optional endpoint indices.</summary>
public sealed record EdgeRecord(CurveRecord Curve, double Start, double End, int? StartVertex, int? EndVertex,
    bool IsRayTraversalReversed, MassAttributeRecord? MassAttribute)
{
    /// <summary>Gets the edge tolerance in model units. Zero represents an exact edge.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public double Tolerance { get; init; }

    /// <summary>Gets the line, circle, or ellipse described by the authored spline in <see cref="Curve"/>.</summary>
    /// <remarks>The edge interval uses the spline's parameter units.</remarks>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public CurveRecord? CurveLabel { get; init; }

    /// <summary>Gets the native carrier kind when its bounded affine form alone cannot distinguish a line from a spline.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public NativeEdgeCarrierRecord? NativeCarrier { get; init; }

    /// <summary>Gets the primary face occurrence followed by the radial order, when stored.</summary>
    /// <remarks>An empty sequence describes a wire edge. Null leaves the order to the receiving kernel.</remarks>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public ImmutableArray<EdgeUseReferenceRecord>? Uses { get; init; }
}

/// <summary>Names one occurrence of an edge on a face, before applying shell-side orientation.</summary>
/// <param name="Face">The index of the face in the body.</param>
/// <param name="LoopIndex">The loop's position within that face.</param>
/// <param name="TrimIndex">The trim's position in the loop's natural traversal.</param>
/// <param name="IsUpper">Whether radial traversal enters above the face. This equals the trim's reversal flag.</param>
public readonly record struct EdgeUseReferenceRecord(int Face, int LoopIndex, int TrimIndex, bool IsUpper);

/// <summary>An oriented UV trim. It refers to one edge or one singular vertex.</summary>
/// <remarks>On a spatial edge, normalized trim and edge parameters refer to the same point.</remarks>
public sealed record TrimRecord(int? Edge, int? SingularVertex, bool IsReversed, CurveRecord ParameterCurve)
{
    /// <summary>Gets the portion of the authored UV curve used by the trim, or null for its whole active domain.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public TrimIntervalRecord? ParameterInterval { get; init; }
}

/// <summary>Represents a bounded interval in the authored parameters of a UV curve.</summary>
public readonly record struct TrimIntervalRecord(double Start, double End);

/// <summary>An oriented boundary or a point loop with no UV trims.</summary>
public sealed record LoopRecord(ImmutableArray<TrimRecord> Trims)
{
    /// <summary>Gets the vertex index of a point loop, when present.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public int? Vertex { get; init; }

    /// <summary>Creates a point loop for use inside a face boundary.</summary>
    /// <param name="vertex">The index of the point in the B-rep's vertex table.</param>
    public static LoopRecord FromVertex(int vertex) => new([]) { Vertex = vertex };
}

/// <summary>A bounded surface with the outer loop followed by inner loops.</summary>
/// <param name="Surface">The authored spline form, or null when <see cref="Plane"/> supplies the support.</param>
/// <param name="Loops">The indices of the outer loop and any inner loops.</param>
/// <param name="FirstSideIsReversed">Whether the first face use runs against the natural chart orientation.</param>
/// <param name="MassAttribute">The optional density and thickness.</param>
public sealed record FaceRecord([property: JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)] SplineSurfaceRecord? Surface,
    ImmutableArray<int> Loops, bool FirstSideIsReversed,
    MassAttributeRecord? MassAttribute)
{
    /// <summary>Gets the authored face tolerance in model units. A zero value uses the body tolerance.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingDefault)]
    public double Tolerance { get; init; }

    /// <summary>Gets the affine plane when the modeled rectangle and loops use the plane's own coordinates.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public PlanarSurfaceRecord? Plane { get; init; }

    /// <summary>Gets the analytic face label or exact round definition supplied with the spline form.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public SurfaceRecord? SurfaceLabel { get; init; }

    /// <summary>Gets the original weighted control net of an imported rational face, when retained.</summary>
    /// <remarks>Readers must check this form against the current spline before using it after edits or exchange.</remarks>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public HomogeneousSplineSurfaceRecord? NativeRationalForm { get; init; }

    /// <summary>Gets the optional certified round carried by an analytic cylindrical label.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public ExactRoundSurfaceRecord? ExactRoundDefinition { get; init; }

    /// <summary>Gets the procedural definition and its chart map for this face's own form.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public ProceduralBlendFaceRecord? ProceduralBlend { get; init; }

    /// <summary>Gets the optional screw wall definition carried by this face's spline.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public ScrewSweepFaceDefinitionRecord? ScrewSweep { get; init; }

    /// <summary>Gets the native screw label retained for exchange on this face's unmodified spline and chart.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public NativeScrewSweepProvenanceRecord? NativeScrewSweepProvenance { get; init; }

    /// <summary>Gets the retained draft definition associated with this planar or conic face.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public DraftFaceDefinitionRecord? Draft { get; init; }

    /// <summary>Gets the modeled rectangle in the support's parameters, or null for a spline's natural domain.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public FaceDomainRecord? ModeledDomain { get; init; }

    /// <summary>Creates a face record in the supplied plane's original UV coordinates.</summary>
    /// <param name="plane">The defining vectors or three points of the affine plane.</param>
    /// <param name="domain">The finite modeled rectangle that contains the face trims.</param>
    /// <param name="loops">The indices of the outer loop and any inner loops.</param>
    /// <param name="firstSideIsReversed">Whether the first face use runs against the natural chart orientation.</param>
    /// <param name="massAttribute">The optional density and thickness.</param>
    /// <returns>A face with the supplied plane as its parameterization.</returns>
    /// <exception cref="ArgumentNullException">The plane is null.</exception>
    public static FaceRecord FromPlane(PlanarSurfaceRecord plane, FaceDomainRecord domain, ImmutableArray<int> loops,
        bool firstSideIsReversed = false, MassAttributeRecord? massAttribute = null)
    {
        ArgumentNullException.ThrowIfNull(plane);
        return new(null, loops, firstSideIsReversed, massAttribute) { Plane = plane, ModeledDomain = domain };
    }
}

/// <summary>Represents the modeled rectangle of a face in its support's coordinates.</summary>
public readonly record struct FaceDomainRecord(double UStart, double VStart, double UEnd, double VEnd);

/// <summary>A face use within a boundary shell.</summary>
public readonly record struct FaceUseRecord(int Face, bool IsReversed);

/// <summary>A shell of oriented faces and optional wires, a wire shell, or an isolated vertex shell.</summary>
public sealed record ShellRecord(ImmutableArray<FaceUseRecord> Faces, ImmutableArray<int> WireEdges)
{
    /// <summary>Gets the vertex index when this shell consists of one isolated point.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public int? Vertex { get; init; }

    /// <summary>Creates a shell consisting of an isolated vertex in one region.</summary>
    /// <param name="vertex">The index of the point in the B-rep's vertex table.</param>
    public static ShellRecord FromVertex(int vertex) => new([], []) { Vertex = vertex };
}

/// <summary>A use of a shell by a region, with optional reversal of its face uses.</summary>
public readonly record struct ShellUseRecord(int Shell, bool IsReversed);

/// <summary>A region in space. Bounded voids and the unbounded exterior have separate flags.</summary>
public sealed record RegionRecord(bool IsExterior, bool IsVoid, ImmutableArray<ShellUseRecord> Shells);

/// <summary>Portable topology and geometry records in model units.</summary>
public sealed partial record BrepRecord(int Version, ImmutableArray<VertexRecord> Vertices, ImmutableArray<EdgeRecord> Edges,
    ImmutableArray<LoopRecord> Loops, ImmutableArray<FaceRecord> Faces, ImmutableArray<ShellRecord> Shells,
    ImmutableArray<RegionRecord> Regions)
{
    /// <summary>The current TedToolkit B-rep record version.</summary>
    public const int CurrentVersion = 1;

    /// <summary>Gets the body's model-space tolerance override, or null to use the kernel default.</summary>
    [JsonIgnore(Condition = JsonIgnoreCondition.WhenWritingNull)]
    public double? Tolerance { get; init; }

    /// <summary>Validates the record version, topology references, and basic finite-value requirements.</summary>
    /// <exception cref="ArgumentException">A table, index, or stored value is invalid.</exception>
    public void ValidateStructure() => ValidateStructure(allowVertexOnlyFaces: false);

    internal void ValidateStructure(bool allowVertexOnlyFaces) => ValidateStructure(allowVertexOnlyFaces, validateRadialUses: true);

    private void ValidateStructure(bool allowVertexOnlyFaces, bool validateRadialUses)
    {
        Require(Version == CurrentVersion, "Unsupported B-rep record version.");
        Require(Tolerance is not { } tolerance || tolerance >= 0 && double.IsFinite(tolerance), "Invalid body tolerance.");
        Require(!Vertices.IsDefault && !Edges.IsDefault && !Loops.IsDefault && !Faces.IsDefault &&
            !Shells.IsDefault && !Regions.IsDefault, "B-rep tables must be present.");
        foreach (var vertex in Vertices)
            Require(vertex is not null && vertex.Point.IsFinite && IsFinite(vertex.MassAttribute) &&
                double.IsFinite(vertex.Tolerance) && vertex.Tolerance >= 0, "Invalid vertex record.");
        foreach (var edge in Edges)
        {
            Require(edge is not null && edge.Curve is not null && double.IsFinite(edge.Start) &&
                double.IsFinite(edge.End) && edge.End >= edge.Start && IsFinite(edge.MassAttribute) &&
                double.IsFinite(edge.Tolerance) && edge.Tolerance >= 0, "Invalid edge record.");
            Require(edge.Curve is not UvCurveRecord, "A spatial edge requires a model-space curve.");
            ValidateCurve(edge.Curve);
            // Standalone curves and intersection leaders can carry repeated samples.
            if (edge.Curve is PolylineRecord polyline)
                for (var i = 1; i < polyline.Points.Length; i++)
                    Require(polyline.Points[i - 1] != polyline.Points[i], "A B-rep edge contains a collapsed polyline segment.");
            if (edge.CurveLabel is { } label)
                ValidateEdgeForm(edge, label);
            else
                ValidateEdgeInterval(edge);
            Require(edge.NativeCarrier is null or { IsWellFormed: true }, "Invalid native edge carrier provenance.");
            if (edge.StartVertex is int start)
                CheckIndex(start, Vertices.Length);
            if (edge.EndVertex is int end)
                CheckIndex(end, Vertices.Length);
        }
        var faceEdges = new bool[Edges.Length];
        foreach (var loop in Loops)
        {
            Require(loop is not null && !loop.Trims.IsDefault && loop.Trims.IsEmpty == loop.Vertex.HasValue,
                "A loop must contain either trims or one vertex.");
            if (loop.Vertex is int vertex)
                CheckIndex(vertex, Vertices.Length);
            foreach (var trim in loop.Trims)
            {
                Require(trim is not null && trim.ParameterCurve is not null &&
                    (trim.Edge.HasValue ^ trim.SingularVertex.HasValue), "A trim needs exactly one topological reference.");
                if (trim.ParameterCurve is UvCurveRecord uv)
                    uv.ValidateStructure();
                else
                    ValidateCurve(trim.ParameterCurve);
                ValidateTrimInterval(trim);
                if (trim.Edge is int edge)
                {
                    CheckIndex(edge, Edges.Length);
                    faceEdges[edge] = true;
                }
                else
                    CheckIndex(trim.SingularVertex!.Value, Vertices.Length);
            }
        }
        var nativeScrewBudget = NativeScrewSweepProvenanceRecord.MaximumBodyValues;
        foreach (var face in Faces)
        {
            Require(face is not null && !face.Loops.IsDefault &&
                IsFinite(face.MassAttribute) && face.Tolerance >= 0 && double.IsFinite(face.Tolerance), "Invalid face record.");
            if (face.Plane is { } plane)
            {
                Require(face.Surface is null && face.SurfaceLabel is null && face.ModeledDomain.HasValue,
                    "A planar face requires a modeled rectangle and one surface definition.");
                ValidateFacePlane(plane, face.ModeledDomain.Value);
            }
            else
            {
                Require(face.Surface is not null, "A spline face requires a spline form.");
                face.Surface.ValidateStructure();
                if (face.ModeledDomain is { } domain)
                    ValidateFaceDomain(face.Surface, domain);
                if (face.SurfaceLabel is { } label)
                {
                    Require(label is not (MixedCornerDefinitionRecord or SetbackCornerDefinitionRecord or SectionBlendDefinitionRecord or
                        OffsetFaceDefinitionRecord or WeldBeadSectionDefinitionRecord) ||
                        face.ProceduralBlend is null,
                        "A face supplies one construction rule.");
                    ValidateFaceLabel(label);
                }
            }
            face.NativeRationalForm?.ValidateStructure();
            face.ProceduralBlend?.ValidateStructure();
            if (face.ExactRoundDefinition is { } exact)
            {
                Require(face.SurfaceLabel is CylinderSurfaceRecord && face.Surface is not null &&
                    face.ProceduralBlend is null && face.ScrewSweep is null && face.NativeScrewSweepProvenance is null && face.Draft is null,
                    "An analytic round definition requires a cylindrical spline face and one construction rule.");
                ValidateExactRound(exact);
            }
            if (face.NativeScrewSweepProvenance is { } nativeScrew)
            {
                Require(face.Surface is not null, "A native screw label requires an authored spline.");
                nativeScrew.ValidateStructure(ref nativeScrewBudget);
            }
            if (face.ScrewSweep is { } screw)
            {
                Require(face.Surface is not null && face.ProceduralBlend is null && face.Draft is null,
                    "A screw wall uses a spline and one construction rule.");
                screw.ValidateStructure();
            }
            if (face.Draft is { } draft)
            {
                draft.ValidateStructure();
                var supportMatches = draft.Source.Support is PlanarSurfaceRecord ? face.Plane is not null :
                    face.SurfaceLabel is CylinderSurfaceRecord or ConeSurfaceRecord;
                Require(supportMatches && face.ProceduralBlend is null,
                    "A draft requires a matching planar or radial face support and one construction rule.");
            }
            foreach (var loop in face.Loops)
                CheckIndex(loop, Loops.Length);
            Require(face.Loops.IsEmpty || Loops[face.Loops[0]].Vertex is null ||
                allowVertexOnlyFaces && face.Loops.All(loop => Loops[loop].Vertex.HasValue), "A vertex loop can only be an inner loop.");
        }
        foreach (var shell in Shells)
        {
            Require(shell is not null && !shell.Faces.IsDefault && !shell.WireEdges.IsDefault, "Invalid shell record.");
            if (shell.Vertex is int vertex)
            {
                Require(shell.Faces.IsEmpty && shell.WireEdges.IsEmpty, "A vertex shell consists of one isolated vertex.");
                CheckIndex(vertex, Vertices.Length);
            }
            foreach (var face in shell.Faces)
                CheckIndex(face.Face, Faces.Length);
            foreach (var edge in shell.WireEdges)
            {
                CheckIndex(edge, Edges.Length);
                Require(!faceEdges[edge], "A wire edge cannot also be used by a face trim.");
            }
        }

        var shellSides = new int[Shells.Length];
        var exterior = 0;
        foreach (var region in Regions)
        {
            Require(region is not null && !region.Shells.IsDefault, "Invalid region record.");
            if (region.IsExterior)
            {
                Require(!region.IsVoid, "The exterior has its own region flag.");
                exterior++;
            }
            for (var i = 0; i < region.Shells.Length; i++)
            {
                var shell = region.Shells[i];
                CheckIndex(shell.Shell, Shells.Length);
                var definition = Shells[shell.Shell];
                var side = shell.IsReversed ? 2 : 1;
                if (definition.Faces.IsEmpty)
                {
                    Require(shellSides[shell.Shell] == 0, "A wire or vertex shell lies in one region.");
                    if (definition.Vertex.HasValue || !definition.WireEdges.IsEmpty)
                        Require(region.IsExterior || i > 0, "A lower-dimensional shell cannot enclose a region.");
                }
                Require(definition.Vertex is null || !shell.IsReversed, "A vertex shell has no reversed side.");
                Require((shellSides[shell.Shell] & side) == 0, "A shell side is listed more than once.");
                shellSides[shell.Shell] |= side;
            }
        }
        Require(exterior <= 1 && shellSides.All(side => side != 0), "Invalid exterior or unused shell.");
        if (validateRadialUses && Edges.Any(edge => edge.Uses.HasValue))
            ValidateRadialUses();
    }

    private static bool IsFinite(MassAttributeRecord? value) =>
        value is not { } attribute || double.IsFinite(attribute.Density) && double.IsFinite(attribute.Dimension);

    private static void ValidateEdgeForm(EdgeRecord edge, CurveRecord label)
    {
        Require(label is SegmentRecord or CircleRecord or EllipseRecord,
            "A spline edge label requires a segment, circle, or ellipse.");
        ValidateCurve(label);
        Require(label is not CircleRecord { Radius: 0 } && (label is not SegmentRecord line || line.Start != line.End),
            "The edge label must describe a noncollapsed curve.");
        const double minimumWeight = 1e-12;
        var (knots, degree) = edge.Curve switch
        {
            SplineCurveRecord spline when spline.Weights.All(weight => weight >= minimumWeight) => (spline.Knots, spline.Degree),
            HomogeneousSplineCurveRecord spline when spline.Degree > 0 &&
                spline.Controls.All(control => control.Weight >= minimumWeight) => (spline.Knots, spline.Degree),
            _ => throw new ArgumentException("A labeled edge requires a polynomial or positive-weight spline form.", nameof(edge)),
        };
        Require(knots[degree] <= edge.Start && edge.Start < edge.End && edge.End <= knots[knots.Length - degree - 1],
            "The modeled edge interval must lie in the natural spline domain.");
    }

    private static void ValidateFaceDomain(SplineSurfaceRecord surface, FaceDomainRecord domain)
    {
        Require(surface.KnotsU[surface.DegreeU] <= domain.UStart && domain.UStart < domain.UEnd &&
            domain.UEnd <= surface.KnotsU[surface.KnotsU.Length - surface.DegreeU - 1] &&
            surface.KnotsV[surface.DegreeV] <= domain.VStart && domain.VStart < domain.VEnd &&
            domain.VEnd <= surface.KnotsV[surface.KnotsV.Length - surface.DegreeV - 1],
            "The modeled face rectangle must lie in the natural spline domain.");
    }

    private static void ValidateFacePlane(PlanarSurfaceRecord plane, FaceDomainRecord domain)
    {
        Require(domain.UStart < domain.UEnd && double.IsFinite(domain.UEnd - domain.UStart) &&
            domain.VStart < domain.VEnd && double.IsFinite(domain.VEnd - domain.VStart),
            "A planar face requires finite, increasing parameter intervals.");
        Require(plane switch
        {
            PlaneSurfaceRecord axes => axes.Origin.IsFinite && axes.AxisU.IsFinite && axes.AxisV.IsFinite,
            PlaneThroughPointsRecord points => points.Origin.IsFinite && points.PointU.IsFinite && points.PointV.IsFinite,
            _ => false,
        }, "Invalid planar face support.");
    }

    private static void ValidateFaceLabel(SurfaceRecord label)
    {
        switch (label)
        {
            case CylinderSurfaceRecord cylinder:
                Require(IsFiniteFrame(cylinder.Frame) && IsPositiveRadius(cylinder.Radius), "Invalid cylindrical face label.");
                break;
            case ConeSurfaceRecord cone:
                Require(IsFiniteFrame(cone.Frame) && cone.RadiusAtOrigin >= 0 && double.IsFinite(cone.RadiusAtOrigin) &&
                    Math.Abs(cone.HalfAngleRadians) < Math.PI / 2, "Invalid conical face label.");
                break;
            case SphereSurfaceRecord sphere:
                Require(IsFiniteFrame(sphere.Frame) && IsPositiveRadius(sphere.Radius), "Invalid spherical face label.");
                break;
            case BallPatchSurfaceRecord ball:
                Require(ball.Center.IsFinite && IsPositiveRadius(ball.Radius), "Invalid ball-patch label.");
                break;
            case ExactRoundSurfaceRecord round:
                ValidateExactRound(round);
                break;
            case OffsetFaceDefinitionRecord offset:
                ValidateOffsetFace(offset);
                break;
            case MixedCornerDefinitionRecord corner:
                corner.ValidateStructure();
                break;
            case SetbackCornerDefinitionRecord setback:
                setback.ValidateStructure();
                break;
            case SectionBlendDefinitionRecord section:
                section.ValidateStructure();
                break;
            case WeldBeadSectionDefinitionRecord weld:
                weld.ValidateStructure();
                break;
            case TorusSurfaceRecord torus:
                Require(IsFiniteFrame(torus.Frame) && IsPositiveRadius(torus.MajorRadius) && IsPositiveRadius(torus.MinorRadius) &&
                    Math.Abs(torus.TubeStartRadians) <= Math.Tau, "Invalid toroidal face label.");
                break;
            case PlacedRevolutionSurfaceRecord revolution:
                Require(revolution.AxisOrigin.IsFinite && revolution.AxisDirection.IsFinite &&
                    revolution.AxisDirection != default && revolution.PlacementMatrix is { IsDefault: false, Length: 16 } &&
                    revolution.PlacementMatrix.All(double.IsFinite) &&
                    revolution.Profile is (SegmentRecord or PolylineRecord or SplineCurveRecord or HomogeneousSplineCurveRecord or
                        CircleRecord { Radius: > 0 } or EllipseRecord),
                    "Invalid placed revolution face label.");
                ValidateCurve(revolution.Profile);
                break;
            case LinearExtrusionSurfaceRecord extrusion:
                Require(extrusion.Profile is not null && extrusion.TranslationPerUnit.IsFinite && extrusion.TranslationPerUnit != default &&
                    extrusion.AnalyticDomain is { } domain && domain.UStart < domain.UEnd && domain.VStart < domain.VEnd &&
                    double.IsFinite(domain.UEnd - domain.UStart) && double.IsFinite(domain.VEnd - domain.VStart),
                    "An extrusion face label requires a profile, a nonzero vector, and a finite generating rectangle.");
                ValidateCurve(extrusion.Profile);
                break;
            default:
                throw new ArgumentException("This surface kind cannot label a spline face.", nameof(label));
        }
    }

    private static void ValidateOffsetFace(OffsetFaceDefinitionRecord offset)
    {
        Require(double.IsFinite(offset.Distance) && offset.Distance != 0 &&
            double.IsFinite(offset.FormDeviationBound) && offset.FormDeviationBound >= 0 &&
            offset.ParameterMap.Origin.IsFinite && offset.ParameterMap.Scale.IsFinite &&
            offset.ParameterMap.Scale.X != 0 && offset.ParameterMap.Scale.Y != 0,
            "An offset face requires finite values and a nonsingular parameter map.");
        switch (offset.Basis)
        {
            case SplineSurfaceRecord spline:
                spline.ValidateStructure();
                break;
            case HomogeneousSplineSurfaceRecord homogeneous:
                homogeneous.ValidateStructure();
                break;
            default:
                throw new ArgumentException("An offset face requires a spline basis.", nameof(offset));
        }
    }

    private static bool IsFiniteFrame(FrameRecord frame) => frame.Origin.IsFinite && frame.XAxis.IsFinite && frame.YAxis.IsFinite;

    private static bool IsPositiveRadius(double radius) => radius > 0 && double.IsFinite(radius);

    internal static void ValidateCurve(CurveRecord curve)
    {
        switch (curve)
        {
            case SplineCurveRecord spline:
                Require(!spline.Controls.IsDefault && AxisCount(spline.Degree, spline.Knots) == spline.Controls.Length,
                    "Invalid spline curve dimensions.");
                ValidateControls(spline.Controls, spline.Weights);
                break;
            case SegmentRecord segment:
                Require(segment.Start.IsFinite && segment.End.IsFinite, "Invalid segment coordinates.");
                break;
            case CircleRecord circle:
                Require(circle.Center.IsFinite && circle.XAxis.IsFinite && circle.YAxis.IsFinite &&
                    double.IsFinite(circle.Radius) && circle.Radius >= 0, "Invalid circle record.");
                break;
            case EllipseRecord ellipse:
                Require(ellipse.Center.IsFinite && ellipse.XAxis.IsFinite && ellipse.YAxis.IsFinite &&
                    double.IsFinite(ellipse.XRadius) && ellipse.XRadius > 0 &&
                    double.IsFinite(ellipse.YRadius) && ellipse.YRadius > 0, "Invalid ellipse record.");
                break;
            case PolylineRecord polyline:
                Require(!polyline.Points.IsDefault && polyline.Points.Length >= 2 &&
                    polyline.Points.All(point => point.IsFinite), "Invalid polyline points.");
                break;
            case HomogeneousSplineCurveRecord spline:
                Require(!spline.Controls.IsDefault && AxisCount(spline.Degree, spline.Knots, minimumDegree: 0) == spline.Controls.Length &&
                    spline.Controls.All(control => control.IsFinite), "Invalid homogeneous spline controls.");
                break;
            case SurfaceIntersectionCurveRecord trace:
                Require(trace.FirstSurface is not null && trace.SecondSurface is not null &&
                    trace.Leader is (SegmentRecord or PolylineRecord or SplineCurveRecord or HomogeneousSplineCurveRecord) &&
                    trace.Tolerance is >= 0 and <= 1_000, "Invalid intersection curve record.");
                ValidateCurve(trace.Leader);
                break;
            case CurveOnSurfaceRecord trace:
                Require(trace.Surface is not null && trace.Parameters is not null, "A curve on a surface requires a support and a UV spline.");
                trace.Surface.ValidateStructure();
                ValidateCurve(trace.Parameters);
                Require(trace.Parameters.Controls.All(point => point.Z == 0), "The parameter spline must lie in the UV plane.");
                var domain = trace.SurfaceDomain;
                Require(domain.UStart < domain.UEnd && double.IsFinite(domain.UEnd - domain.UStart) &&
                    domain.VStart < domain.VEnd && double.IsFinite(domain.VEnd - domain.VStart), "Invalid curve-on-surface rectangle.");
                if (!(trace.ContinueEndSpans || trace.UseStoredUv))
                    ValidateFaceDomain(trace.Surface, domain);
                break;
        }
    }

    internal static int AxisCount(int degree, ImmutableArray<double> knots, int minimumDegree = 1)
    {
        Require(!knots.IsDefault && degree >= minimumDegree && (long)knots.Length >= 2L * degree + 2, "Invalid knot vector dimensions.");
        for (var i = 0; i < knots.Length; i++)
            Require(double.IsFinite(knots[i]) && (i == 0 || knots[i - 1] <= knots[i]), "Invalid knot values.");
        var count = knots.Length - degree - 1;
        Require(knots[degree] < knots[count], "The active spline domain must have positive width.");
        return count;
    }

    internal static void ValidateControls(ImmutableArray<Coordinate3> controls, ImmutableArray<double> weights)
    {
        Require(!weights.IsDefault && (weights.IsEmpty || weights.Length == controls.Length), "Invalid spline weight count.");
        Require(controls.All(point => point.IsFinite) && weights.All(weight => double.IsFinite(weight) && weight > 0),
            "Invalid spline controls or weights.");
    }

    private static void CheckIndex(int index, int count) => Require((uint)index < count, "A topology index is out of range.");

    internal static void Require([DoesNotReturnIf(false)] bool condition, string message)
    {
        if (!condition)
            throw new ArgumentException(message);
    }
}
